require "spec"
require "../src/garnet-physics3d-scene"

private alias P3 = Garnet::Physics3D
private alias PS3 = Garnet::Physics3D::Scene
private alias V3 = Garnet::Math::Vec3

private def sphere(at : V3, kind = P3::BodyKind::Dynamic, sensor = false)
  PS3::BodyDescription.new(kind, at, [P3::ColliderPart.new(:sphere, V3.new(0.5_f32, 0_f32, 0_f32))], sensor: sensor)
end

describe Garnet::Physics3D::Scene::Plugin do
  it "creates bodies from descriptions, writes Pose3D and preserves Transform3D" do
    world = Garnet::World.new
    plugin = world.add_plugin(PS3::Plugin.new(units_per_meter: 2))
    physics = world.resource(P3::World)
    offset = Garnet::Scene::Components::Transform3D.new(position: V3.new(0_f32, 0_f32, 1_f32))
    entity = world.spawn(sphere(V3.new(1_f32, 3_f32, 0_f32)), offset)
    body = plugin.body?(entity).not_nil!
    entity[Garnet::Scene::Components::Pose3D].matrix[0, 3].should eq(2_f32)
    world.frame(1_f32 / 60)
    entity[Garnet::Scene::Components::Pose3D].matrix[1, 3].should be < 6_f32
    entity[Garnet::Scene::Components::Transform3D].should eq(offset)
    world.schedule.systems.map(&.name).should contain("physics3d.step")
    world.destroy(entity)
    world.frame(0_f32)
    physics.includes?(body).should be_false
    world.close
    physics.closed?.should be_true
  end

  it "emits entity contact and trigger events in FixedUpdate" do
    world = Garnet::World.new
    world.add_plugin(PS3::Plugin.new)
    floor = world.spawn(PS3::BodyDescription.new(:static, V3.new(0_f32, -0.5_f32, 0_f32),
      [P3::ColliderPart.new(:box, V3.new(5_f32, 0.5_f32, 5_f32))]))
    zone = world.spawn(sphere(V3.new(0_f32, 2_f32, 0_f32), P3::BodyKind::Static, sensor: true))
    ball = world.spawn(sphere(V3.new(0_f32, 4_f32, 0_f32)))
    began = [] of PS3::ContactBegan
    entered = [] of PS3::TriggerEntered
    world.schedule.add(:update, name: "test.collect") do |w, _|
      w.events(PS3::ContactBegan) { |event| began << event }
      w.events(PS3::TriggerEntered) { |event| entered << event }
    end
    120.times { world.frame(1_f32 / 60) }
    began.any? { |event| event.involves?(floor) && event.other(floor).same?(ball) }.should be_true
    entered.map { |event| {event.sensor, event.visitor} }.should contain({zone, ball})
    world.close
  end

  it "rejects a borrowed world with a different timestep" do
    physics = P3::World.new(1_f32 / 30)
    expect_raises(P3::Error, "timesteps") { Garnet::World.new.add_plugin(PS3::Plugin.new(physics)) }
    physics.close
  end

  it "teleports bodies and sets velocities from command components" do
    world = Garnet::World.new
    plugin = world.add_plugin(PS3::Plugin.new(units_per_meter: 2, gravity: V3.new(0_f32, 0_f32, 0_f32)))
    physics = plugin.physics
    entity = world.spawn(sphere(V3.new(1_f32, 3_f32, 0_f32)))
    before = plugin.body?(entity).not_nil!

    entity << PS3::Teleport.new(V3.new(10_f32, 2_f32, -4_f32))
    body = plugin.body?(entity).not_nil!
    body.should eq(before) # moved in place, not recreated
    physics.position(body).should eq(V3.new(5_f32, 1_f32, -2_f32))
    pose = entity[Garnet::Scene::Components::Pose3D].matrix
    {pose[0, 3], pose[1, 3], pose[2, 3]}.should eq({10_f32, 2_f32, -4_f32})
    entity[PS3::Teleport]?.should be_nil
    # The description still names the authored position, so the next step
    # keeps the moved body instead of recreating it.
    world.frame(1_f32 / 60)
    plugin.body?(entity).should eq(body)

    entity << PS3::SetVelocity.new(V3.new(120_f32, 0_f32, 0_f32))
    entity[PS3::SetVelocity]?.should be_nil
    world.frame(1_f32 / 60)
    physics.position(body).x.should be_close(6_f32, 1e-3_f32)
    world.close
  end

  it "applies commands added before the body exists at the next step" do
    world = Garnet::World.new
    plugin = world.add_plugin(PS3::Plugin.new(gravity: V3.new(0_f32, 0_f32, 0_f32)))
    entity = Garnet::Entity.new
    entity << PS3::Teleport.new(V3.new(0_f32, 0_f32, 7_f32))
    entity << sphere(V3.new(0_f32, 0_f32, 0_f32))
    world.adopt(entity)
    world.frame(1_f32 / 60)
    plugin.physics.position(plugin.body?(entity).not_nil!).z.should be_close(7_f32, 1e-4_f32)
    entity[PS3::Teleport]?.should be_nil
    world.close
  end

  it "teleports a borrowed body and keeps its velocity" do
    world = Garnet::World.new
    plugin = world.add_plugin(PS3::Plugin.new(gravity: V3.new(0_f32, 0_f32, 0_f32)))
    borrowed = plugin.physics.sphere(:dynamic, 0.5)
    plugin.physics.velocity(borrowed, V3.new(0_f32, 0_f32, 3_f32))
    entity = world.spawn(PS3::BodyBinding.new(borrowed))
    entity << PS3::Teleport.new(V3.new(1_f32, 0_f32, 0_f32))
    plugin.physics.position(borrowed).x.should be_close(1_f32, 1e-5_f32)
    world.frame(1_f32 / 60)
    plugin.physics.position(borrowed).z.should be_close(0.05_f32, 1e-3_f32)
    world.close
  end

  it "simulates each Space subtree in its own world" do
    world = Garnet::World.new
    plugin = world.add_plugin(PS3::Plugin.new)
    floor = ->(parent : Garnet::Entity?) do
      world.spawn(PS3::BodyDescription.new(:static, V3.new(0_f32, -0.5_f32, 0_f32),
        [P3::ColliderPart.new(:box, V3.new(5_f32, 0.5_f32, 5_f32))]), parent: parent)
    end
    room = world.spawn(PS3::Space.new)
    floor.call(room)
    # Detached subtrees adopted later land in their space too.
    cellar = Garnet::Entity.new
    cellar << PS3::Space.new(gravity: V3.new(0_f32, 0_f32, 0_f32))
    drifter = Garnet::Entity.new
    drifter << sphere(V3.new(0_f32, 3_f32, 0_f32))
    cellar << drifter
    world.adopt(cellar)
    # Same coordinates: one ball in the room, one outside any space.
    inside = world.spawn(sphere(V3.new(0_f32, 2_f32, 0_f32)), parent: room)
    outside = world.spawn(sphere(V3.new(0_f32, 2_f32, 0_f32)))

    plugin.space_root?(inside).should be(room)
    plugin.space_root?(outside).should be_nil
    room_world = plugin.physics(inside)
    room_world.should_not be(plugin.physics)
    plugin.physics(outside).should be(plugin.physics)
    room_world.includes?(plugin.body?(inside).not_nil!).should be_true
    room_world.includes?(plugin.body?(outside).not_nil!).should be_false
    plugin.physics(drifter).should be(plugin.spaces[cellar])

    began = [] of PS3::ContactBegan
    world.on_event(PS3::ContactBegan) { |event| began << event }
    90.times { world.frame(1_f32 / 60) }
    # The room's ball rests on the room's floor; the other falls through,
    # and the cellar has no gravity.
    room_world.position(plugin.body?(inside).not_nil!).y.should be_close(0.5_f32, 0.05_f32)
    plugin.physics.position(plugin.body?(outside).not_nil!).y.should be < -1_f32
    plugin.physics(drifter).position(plugin.body?(drifter).not_nil!).y.should eq(3_f32)
    began.any?(&.involves?(inside)).should be_true
    began.any?(&.involves?(outside)).should be_false

    # Commands and borrowed bodies use the space's world.
    inside << PS3::Teleport.new(V3.new(1_f32, 0.5_f32, 0_f32))
    moved = plugin.body?(inside).not_nil!
    room_world.position(moved).x.should eq(1_f32)
    post = room_world.sphere(:static, 0.25, at: V3.new(-3_f32, 0.25_f32, 0_f32))
    marker = world.spawn(PS3::BodyBinding.new(post), parent: room)
    plugin.body?(marker).should eq(post)
    world.frame(1_f32 / 60)
    marker[Garnet::Scene::Components::Pose3D].matrix[0, 3].should eq(-3_f32)

    # Parked spaces don't step.
    room.mut(PS3::Space).active = false
    inside << PS3::SetVelocity.new(V3.new(0_f32, 5_f32, 0_f32))
    before = room_world.position(plugin.body?(inside).not_nil!)
    10.times { world.frame(1_f32 / 60) }
    room_world.position(plugin.body?(inside).not_nil!).should eq(before)

    # Destroying the root closes its world.
    world.destroy(room)
    world.frame(1_f32 / 60)
    room_world.closed?.should be_true
    plugin.spaces.has_key?(room).should be_false
    world.close
    plugin.spaces.should be_empty
  end

  it "emits ImpactOccurred and JointBroken ECS events during physics steps" do
    world = Garnet::World.new
    plugin = PS3::Plugin.new
    world.add_plugin(plugin)

    floor = world.spawn(PS3::BodyDescription.new(:static, V3.new(0_f32, -0.5_f32, 0_f32),
      [Garnet::Physics3D::ColliderPart.new(:box, V3.new(5_f32, 0.5_f32, 5_f32))]))
    drop = world.spawn(PS3::BodyDescription.new(:dynamic, V3.new(0_f32, 4_f32, 0_f32),
      [Garnet::Physics3D::ColliderPart.new(:sphere, V3.new(0.5_f32, 0_f32, 0_f32))]))
    anchor = world.spawn(PS3::BodyDescription.new(:static, V3.new(3_f32, 3_f32, 0_f32),
      [Garnet::Physics3D::ColliderPart.new(:box, V3.new(0.25_f32, 0.25_f32, 0.25_f32))]))
    weight = world.spawn(PS3::BodyDescription.new(:dynamic, V3.new(3_f32, 2_f32, 0_f32),
      [Garnet::Physics3D::ColliderPart.new(:box, V3.new(0.5_f32, 0.5_f32, 0.5_f32))]))

    drop_body = plugin.body?(drop).not_nil!
    plugin.physics.impact_threshold(drop_body, 0.01_f32)
    joint = plugin.physics.fixed_joint(plugin.body?(anchor).not_nil!, plugin.body?(weight).not_nil!,
      first_anchor: V3.new(0_f32, -0.5_f32, 0_f32), second_anchor: V3.new(0_f32, 0.5_f32, 0_f32), break_impulse: 0.001_f32)

    impacts = [] of PS3::ImpactOccurred
    broken = [] of PS3::JointBroken
    world.on_event(PS3::ImpactOccurred) { |event| impacts << event }
    world.on_event(PS3::JointBroken) { |event| broken << event }

    90.times { world.frame(1_f32 / 60) }
    impacts.any? { |event| event.involves?(drop) && event.involves?(floor) }.should be_true
    broken.any? { |event| event.joint == joint }.should be_true
    world.close
  end
end
