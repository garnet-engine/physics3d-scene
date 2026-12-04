require "spec"
require "../src/garnet-physics3d-scene"

private alias P3 = Garnet::Physics3D
private alias PS3 = Garnet::Physics3D::Scene
private alias V3 = Garnet::Math::Vec3
private alias SC = Garnet::Scene::Components

private def compound_world : Tuple(Garnet::World, PS3::Plugin, P3::World)
  world = Garnet::World.new(fixed_seconds: 1_f32 / 60)
  plugin = world.add_plugin(PS3::Plugin.new)
  {world, plugin, world.resource(P3::World)}
end

private def at(x, y, z, *, yaw = 0_f32) : SC::Transform3D
  SC::Transform3D.new(position: V3.new(x.to_f32, y.to_f32, z.to_f32),
    orientation: Garnet::Math::Quaternion.axis_angle(V3.new(0_f32, 1_f32, 0_f32), yaw.to_f32))
end

private def down_hit(physics : P3::World, x, z) : P3::Body?
  physics.raycast(V3.new(x.to_f32, 10_f32, z.to_f32), V3.new(0_f32, -1_f32, 0_f32), 20_f32).try(&.body)
end

private def cube(half : Float32) : Array(V3)
  corners = [] of V3
  [-half, half].each do |across|
    [-half, half].each do |high|
      [-half, half].each { |deep| corners << V3.new(across, high, deep) }
    end
  end
  corners
end

describe "Several colliders under one RigidBody" do
  it "makes one body of the colliders beneath a RigidBody, posed by their transforms" do
    world, plugin, physics = compound_world
    cart = world.spawn(at(10, 0, 0, yaw: (::Math::PI / 2).to_f32), PS3::RigidBody.new(:kinematic))
    front = world.spawn(at(2, 0, 0), PS3::Collider.box(0.5, 0.5, 0.5), parent: cart)
    holder = world.spawn(at(0, 0, 0), parent: cart)
    back = world.spawn(at(-2, 0, 0), PS3::Collider.sphere(0.5), parent: holder)
    world.frame(0.001_f32)

    body = plugin.body?(cart) || raise "no body"
    plugin.body?(front).should eq(body)
    plugin.body?(back).should eq(body)
    plugin.entity?(body).should be(cart)
    physics.kind(body).kinematic?.should be_true
    # Turned a quarter, the cart's +X runs along world -Z.
    down_hit(physics, 10, -2).should eq(body)
    down_hit(physics, 10, 2).should eq(body)
    down_hit(physics, 12, 0).should be_nil
    plugin.entity?(body, 0).should be(front)
    plugin.entity?(body, 1).should be(back)

    seen = [] of Tuple(Garnet::Entity, V3)
    plugin.each_collider { |entity, _, matrix| seen << {entity, matrix.translation} }
    seen.size.should eq(2)
    seen.find! { |(entity, _)| entity.same?(back) }[1].z.should be_close(2_f32, 1e-4_f32)
    world.close
  end

  it "keeps each part's sensor flag and names the part in trigger events" do
    world, plugin, physics = compound_world
    crate = world.spawn(at(0, 0, 0), PS3::Collider.box(0.5, 0.5, 0.5), PS3::RigidBody.new(:kinematic))
    halo = world.spawn(at(0, 0, 5), PS3::Collider.sphere(1, sensor: true), parent: crate)
    world.frame(0.001_f32)
    body = plugin.body?(crate) || raise "no body"
    down_hit(physics, 0, 5).should be_nil

    world.spawn(at(0, 0, 5.2), PS3::Collider.sphere(0.2), PS3::RigidBody.new(:kinematic))
    entered = [] of Tuple(Garnet::Entity?, Garnet::Entity?)
    world.on_event(PS3::TriggerEntered) { |event| entered << {event.sensor, event.visitor} }
    3.times { world.frame(1_f32 / 60) }
    entered.size.should eq(1)
    entered.first[0].should be(halo)
    plugin.body?(halo).should eq(body)
    world.close
  end

  it "moves a dynamic compound as one, carrying the children" do
    world, plugin, _ = compound_world
    world.spawn(at(0, -1, 0), PS3::Collider.box(20, 1, 20))
    dumbbell = world.spawn(at(0, 3, 0), PS3::RigidBody.new)
    left = world.spawn(at(-1, 0, 0), PS3::Collider.sphere(0.5), parent: dumbbell)
    world.spawn(at(1, 0, 0), PS3::Collider.sphere(0.5), parent: dumbbell)
    120.times { world.frame(1_f32 / 60) }
    scene = Garnet::Scene.new
    scene.world_position_3d(dumbbell).y.should be_close(0.5_f32, 0.1_f32)
    scene.world_position_3d(left).y.should be_close(0.5_f32, 0.1_f32)
    plugin.body?(dumbbell).should_not be_nil
    world.close
  end

  it "rebuilds when parts are added, removed, moved or change hands" do
    world, plugin, physics = compound_world
    rig = world.spawn(at(0, 0, 0), PS3::RigidBody.new(:kinematic))
    arm = world.spawn(at(3, 0, 0), PS3::Collider.box(0.5, 0.5, 0.5), parent: rig)
    world.frame(0.001_f32)
    first = plugin.body?(rig) || raise "no body"

    world.spawn(at(-3, 0, 0), PS3::Collider.box(0.5, 0.5, 0.5), parent: rig)
    second = plugin.body?(rig) || raise "no body"
    second.should_not eq(first)
    down_hit(physics, -3, 0).should eq(second)

    arm << at(3, 0, 4)
    world.frame(0.001_f32)
    third = plugin.body?(rig) || raise "no body"
    down_hit(physics, 3, 4).should eq(third)
    down_hit(physics, 3, 0).should be_nil

    # Moved out from under the RigidBody, the arm is its own static body.
    world.reparent(arm, nil)
    world.frame(0.001_f32)
    own = plugin.body?(arm) || raise "no body"
    own.should_not eq(plugin.body?(rig))
    physics.kind(own).static?.should be_true

    # A RigidBody added above loose colliders takes them in.
    base = world.spawn(at(0, 0, 20))
    loose = world.spawn(at(0, 0, 0), PS3::Collider.sphere(0.5), parent: base)
    world.frame(0.001_f32)
    loose_body = plugin.body?(loose) || raise "no body"
    base << PS3::RigidBody.new(:kinematic)
    world.frame(0.001_f32)
    plugin.body?(base).should eq(plugin.body?(loose))
    physics.includes?(loose_body).should be_false

    rig_body = plugin.body?(rig) || raise "no body"
    world.destroy(rig)
    world.frame(0.001_f32)
    physics.includes?(rig_body).should be_false
    world.close
  end
end

describe Garnet::Physics3D::Scene::MeshHulls do
  it "builds hull colliders from mesh assets, loading each asset once" do
    world, plugin, physics = compound_world
    loads = [] of String
    world.add_resource(PS3::MeshHulls.new(->(asset : String) do
      loads << asset
      asset == "rock.glb" ? cube(1_f32) + [V3.new(0_f32, 0.2_f32, 0_f32)] : nil
    end))
    rock = world.spawn(at(0, 0, 0), PS3::Collider.mesh_hull("rock.glb"))
    world.spawn(at(5, 0, 0), PS3::Collider.mesh_hull("rock.glb"))
    missing = world.spawn(at(10, 0, 0), PS3::Collider.mesh_hull("gone.glb"))
    loads.should eq(["rock.glb", "gone.glb"])

    body = plugin.body?(rock) || raise "no body"
    physics.raycast(V3.new(0_f32, 10_f32, 0.9_f32), V3.new(0_f32, -1_f32, 0_f32), 20_f32).try(&.distance).should eq(9_f32)
    down_hit(physics, 0, 0).should eq(body)
    plugin.body?(missing).should be_nil

    points = [] of Int32
    plugin.each_collider { |entity, collider, _| points << collider.points.size if entity.same?(rock) }
    points.should eq([8])
    world.close
  end

  it "installs a MeshHulls over the plugin's mesh_points and removes it on close" do
    world = Garnet::World.new(fixed_seconds: 1_f32 / 60)
    plugin = world.add_plugin(PS3::Plugin.new(mesh_points: ->(asset : String) { asset == "box.glb" ? cube(0.5_f32) : nil }))
    hulls = world.resource(PS3::MeshHulls)
    hulls.points?("box.glb").try(&.size).should eq(8)
    rock = world.spawn(at(0, 0, 0), PS3::Collider.mesh_hull("box.glb"))
    plugin.body?(rock).should_not be_nil
    world.remove_plugin(PS3::Plugin)
    world.resource?(PS3::MeshHulls).should be_nil

    # A MeshHulls the game installed first is kept.
    other = Garnet::World.new(fixed_seconds: 1_f32 / 60)
    own = other.add_resource(PS3::MeshHulls.new(->(_asset : String) { nil.as(Array(V3)?) }))
    other.add_plugin(PS3::Plugin.new(mesh_points: ->(_asset : String) { cube(1_f32).as(Array(V3)?) }))
    other.resource(PS3::MeshHulls).should be(own)
    other.close
    world.close
  end

  it "keeps a collider's own points over its mesh" do
    hulls = PS3::MeshHulls.new(->(_asset : String) { raise "not loaded" })
    PS3::Collider.convex_hull(cube(1_f32)).with_points(cube(2_f32)).points.should eq(cube(2_f32))
    hulls.forget
  end
end

describe "Garnet::Physics3D::Scene::Obstacles#move" do
  it "walks the character capsule through Rapier's controller with steps and headroom" do
    world, _, _ = compound_world
    obstacles = world.resource(Garnet::Scene::Obstacles3D)
    world.spawn(at(0, -0.5, 0), PS3::Collider.box(20, 0.5, 20))
    world.spawn(at(3, 0.125, 0), PS3::Collider.box(1, 0.125, 5)) # a 0.25-high step from x = 2
    world.spawn(at(-3, 1, 0), PS3::Collider.box(1, 1, 5))        # a 2-high wall from x = -2
    world.spawn(at(0, 3, 4), PS3::Collider.box(5, 0.5, 1))       # a beam 2.5 up across z = 4
    walk = ->(delta : V3, height : Float32) do
      feet = V3.new(0_f32, 0_f32, 0_f32)
      grounded = false
      40.times { feet, grounded = obstacles.move(world, feet, delta, 0.4_f32, height, step: 0.3_f32) }
      {feet, grounded}
    end

    up, on_step = walk.call(V3.new(0.1_f32, 0_f32, 0_f32), 1.8_f32)
    up.x.should be > 2.5_f32
    up.y.should be_close(0.25_f32, 0.03_f32)
    on_step.should be_true

    blocked, _ = walk.call(V3.new(-0.1_f32, 0_f32, 0_f32), 1.8_f32)
    blocked.x.should be_close(-1.6_f32, 0.05_f32)

    under, _ = walk.call(V3.new(0_f32, 0_f32, 0.1_f32), 1.8_f32)
    under.z.should be > 3.9_f32 # passed beneath the beam at z = 3..5
    tall, _ = walk.call(V3.new(0_f32, 0_f32, 0.1_f32), 3_f32)
    tall.z.should be_close(2.6_f32, 0.05_f32)
    world.close
  end

  it "drives CollisionWorld3D#move once a step clearance is set" do
    world, _, _ = compound_world
    hero = world.spawn(at(0, 0, 0), PS3::Collider.capsule(0.4, 1.8), PS3::RigidBody.new(:kinematic))
    world.spawn(at(3, 0.125, 0), PS3::Collider.box(1, 0.125, 5))
    world.frame(0.001_f32)
    collision = Garnet::Scene::CollisionWorld3D.new
    collision.step_clearance = 0.3_f32
    feet = V3.new(0_f32, 0_f32, 0_f32)
    40.times { feet = collision.move(world, feet, V3.new(0.1_f32, 0_f32, 0_f32), 0.4_f32, 1.8_f32, ignore: hero) }
    feet.x.should be > 2.5_f32
    feet.y.should be_close(0.25_f32, 0.03_f32)
    world.close
  end
end
