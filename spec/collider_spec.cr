require "spec"
require "../src/garnet-physics3d-scene"

private alias P3 = Garnet::Physics3D
private alias PS3 = Garnet::Physics3D::Scene
private alias V3 = Garnet::Math::Vec3
private alias SC = Garnet::Scene::Components

private def physics_world(units_per_meter = 1) : Tuple(Garnet::World, PS3::Plugin)
  world = Garnet::World.new(fixed_seconds: 1_f32 / 60)
  plugin = world.add_plugin(PS3::Plugin.new(units_per_meter: units_per_meter))
  {world, plugin}
end

private def body_of(plugin : PS3::Plugin, entity : Garnet::Entity) : P3::Body
  plugin.body?(entity) || raise "#{entity} has no body"
end

private def at(x, y, z, *, yaw = 0_f32, scale = V3.new(1_f32, 1_f32, 1_f32)) : SC::Transform3D
  SC::Transform3D.new(position: V3.new(x.to_f32, y.to_f32, z.to_f32),
    orientation: Garnet::Math::Quaternion.axis_angle(V3.new(0_f32, 1_f32, 0_f32), yaw.to_f32), scale: scale)
end

describe Garnet::Physics3D::Scene::Collider do
  it "creates a static body at the entity's world transform, visible to queries at once" do
    world, plugin = physics_world
    parent = world.spawn(at(10, 0, 0))
    wall = world.spawn(at(0, 1, 0), PS3::Collider.box(1, 1, 1), parent: parent)
    body = body_of(plugin, wall)
    plugin.entity?(body).should be(wall)
    physics = world.resource(P3::World)
    physics.kind(body).static?.should be_true
    physics.position(body).should eq(V3.new(10_f32, 1_f32, 0_f32))
    physics.raycast(V3.new(10_f32, 1_f32, 5_f32), V3.new(0_f32, 0_f32, -1_f32), 10_f32).try(&.body).should eq(body)
    wall[SC::Pose3D]?.should be_nil
    world.close
  end

  it "scales shapes by the world transform and converts scene units" do
    world, plugin = physics_world(units_per_meter: 2)
    post = world.spawn(at(4, 0, 0, scale: V3.new(2_f32, 1_f32, 2_f32)), PS3::Collider.cylinder(1, 2))
    physics = world.resource(P3::World)
    body = body_of(plugin, post)
    physics.position(body).x.should eq(2_f32)
    # Radius 1 scene unit, scaled by 2: one meter around x = 2 m.
    hit = physics.raycast(V3.new(2_f32, 0_f32, 5_f32), V3.new(0_f32, 0_f32, -1_f32), 10_f32)
    (hit.try(&.distance) || 0_f32).should be_close(4_f32, 0.01_f32)
    world.close
  end

  it "follows a moved static entity and rebuilds on shape, scale or kind changes" do
    world, plugin = physics_world
    crate = world.spawn(at(0, 0, 0), PS3::Collider.box(0.5, 0.5, 0.5))
    physics = world.resource(P3::World)
    first = body_of(plugin, crate)
    revision = plugin.collider_revision
    crate << at(3, 0, 0, yaw: 0.5)
    world.frame(0.001_f32)
    plugin.body?(crate).should eq(first)
    physics.position(first).x.should be_close(3_f32, 1e-5_f32)
    plugin.collider_revision.should_not eq(revision)

    crate << PS3::Collider.sphere(0.5)
    world.frame(0.001_f32)
    second = body_of(plugin, crate)
    second.should_not eq(first)
    physics.includes?(first).should be_false

    crate << at(3, 0, 0, scale: V3.new(2_f32, 2_f32, 2_f32))
    world.frame(0.001_f32)
    third = body_of(plugin, crate)
    third.should_not eq(second)

    crate << PS3::RigidBody.new(:kinematic)
    world.frame(0.001_f32)
    physics.kind(body_of(plugin, crate)).kinematic?.should be_true

    crate.delete(PS3::Collider)
    plugin.body?(crate).should be_nil
    world.close
  end

  it "simulates dynamic bodies and writes Pose3D so the world transform matches" do
    world, plugin = physics_world
    parent = world.spawn(at(5, 0, 0))
    world.spawn(at(0, -0.5, 0), PS3::Collider.box(10, 0.5, 10), parent: parent)
    ball = world.spawn(at(0, 3, 0, scale: V3.new(2_f32, 2_f32, 2_f32)), PS3::Collider.sphere(0.25),
      PS3::RigidBody.new(:dynamic), parent: parent)
    120.times { world.frame(1_f32 / 60) }
    physics = world.resource(P3::World)
    body = body_of(plugin, ball)
    physics.position(body).y.should be_close(0.5_f32, 0.05_f32)
    matrix = Garnet::Scene.new.world_transform_3d(ball)
    matrix.translation.x.should be_close(5_f32, 0.01_f32)
    matrix.translation.y.should be_close(physics.position(body).y, 1e-3_f32)
    # The authored scale is kept.
    PS3::Plugin.decompose(matrix)[2].x.should be_close(2_f32, 1e-3_f32)

    ball << PS3::Teleport.new(V3.new(0_f32, 4_f32, 0_f32))
    physics.position(body).y.should be_close(4_f32, 1e-4_f32)
    Garnet::Scene.new.world_transform_3d(ball).translation.y.should be_close(4_f32, 1e-3_f32)
    world.close
  end

  it "drives kinematic bodies toward the entity, pushing dynamic ones" do
    world, plugin = physics_world
    world.spawn(at(0, -0.5, 0), PS3::Collider.box(20, 0.5, 20))
    pusher = world.spawn(at(-3, 0.5, 0), PS3::Collider.box(0.5, 0.5, 0.5), PS3::RigidBody.new(:kinematic))
    crate = world.spawn(at(0, 0.5, 0), PS3::Collider.box(0.4, 0.4, 0.4), PS3::RigidBody.new(:dynamic))
    30.times { world.frame(1_f32 / 60) }
    90.times do |step|
      pusher << at(-3 + step * 0.05, 0.5, 0)
      world.frame(1_f32 / 60)
    end
    physics = world.resource(P3::World)
    physics.position(body_of(plugin, pusher)).x.should be_close(1.45_f32, 0.06_f32)
    physics.position(body_of(plugin, crate)).x.should be > 1.5_f32
    world.close
  end

  it "reports sensor overlaps as trigger events with the sensor entity" do
    world, _ = physics_world
    zone = world.spawn(at(0, 0, 0), PS3::Collider.box(2, 2, 2, sensor: true, tag: "goal"))
    ball = world.spawn(at(0, 5, 0), PS3::Collider.sphere(0.3), PS3::RigidBody.new(:dynamic))
    entered = [] of PS3::TriggerEntered
    world.schedule.add(:update, name: "spec.triggers") { |current, _| current.events(PS3::TriggerEntered) { |hit| entered << hit } }
    90.times { world.frame(1_f32 / 60) }
    entered.any? { |hit| hit.sensor.same?(zone) && hit.visitor.same?(ball) }.should be_true
    zone[PS3::Collider].tag.should eq("goal")
    world.close
  end

  it "refuses an entity with both a Collider and a BodyDescription" do
    world, _ = physics_world
    description = PS3::BodyDescription.new(:static, V3.new, [P3::ColliderPart.new(:sphere, V3.new(1_f32, 0_f32, 0_f32))])
    entity = world.spawn(description)
    expect_raises(P3::Error, /not both/) { entity << PS3::Collider.sphere(1) }
    world.close
  end
end

describe Garnet::Physics3D::Scene::Obstacles do
  it "answers CollisionWorld3D movement queries from physics colliders" do
    world, plugin = physics_world
    world.spawn(at(0, 0, 0), PS3::Collider.cylinder(1, 2))
    world.spawn(at(5, 0, 0, yaw: (::Math::PI / 2).to_f32), PS3::Collider.box(2, 1, 0.25))
    world.spawn(at(0, 0, 8), PS3::Collider.box(1, 1, 1, sensor: true))
    hero = world.spawn(at(1.2, 0, 0), PS3::Collider.capsule(0.4, 1.8), PS3::RigidBody.new(:kinematic))
    world.resource?(Garnet::Scene::Obstacles3D).should be(plugin.obstacles)
    collision = Garnet::Scene::CollisionWorld3D.new

    collision.blocked?(world, 1.2_f32, 0_f32, 0.4_f32, ignore: hero).should be_true
    collision.blocked?(world, 0_f32, 8_f32, 0.4_f32).should be_false
    resolved = collision.resolve_xz(world, V3.new(1.2_f32, 0_f32, 0_f32), 0.4_f32, ignore: hero)
    resolved.x.should be_close(1.4_f32, 0.01_f32)
    # Height-blind by default: a mover standing above the cylinder is still pushed.
    collision.resolve_xz(world, V3.new(1.2_f32, 2_f32, 0_f32), 0.4_f32, ignore: hero).x.should be_close(1.4_f32, 0.01_f32)
    # With a step clearance, the cylinder's top (y = 1) is below a mover at y = 2.
    collision.step_clearance = 0.25_f32
    collision.resolve_xz(world, V3.new(1.2_f32, 2_f32, 0_f32), 0.4_f32, ignore: hero).x.should eq(1.2_f32)

    snapshot = collision.snapshot(world)
    snapshot.blocked?(5_f32, 1.8_f32, 0.1_f32).should be_true # The turned wall runs along Z.
    snapshot.blocked?(6.8_f32, 0_f32, 0.1_f32).should be_false
    snapshot.blocked?(0_f32, 8_f32, 0.1_f32).should be_false
    world.close
  end
end

describe "Garnet::Physics3D::Scene::Plugin without simulation" do
  it "keeps collider bodies in step with entities but never moves them" do
    world = Garnet::World.new(fixed_seconds: 1_f32 / 60)
    plugin = world.add_plugin(PS3::Plugin.new(simulate: false))
    ball = world.spawn(at(0, 3, 0), PS3::Collider.sphere(0.5), PS3::RigidBody.new(:dynamic))
    wall = world.spawn(at(0, 0, 0), PS3::Collider.box(1, 1, 1))
    30.times { world.frame(1_f32 / 60) }
    physics = world.resource(P3::World)
    physics.tick.should eq(0)
    ball[SC::Pose3D]?.should be_nil
    wall << at(5, 0, 0)
    world.frame(1_f32 / 60)
    physics.position(body_of(plugin, wall)).x.should be_close(5_f32, 1e-5_f32)
    world.close
  end
end
