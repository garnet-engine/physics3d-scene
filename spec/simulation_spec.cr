require "spec"
require "../src/garnet-physics3d-scene"

alias BindingPhysics3 = Garnet::Physics3D
alias BindingScene3 = BindingPhysics3::Scene

it "runs authored and manual bodies through identical steps and retires only owned handles" do
  sim = BindingPhysics3::World.new
  manual = BindingPhysics3::World.new
  ecs = Garnet::World.new
  root = ecs.create
  actor = ecs.create(root)
  zone = ecs.create(root)
  v = BindingPhysics3::Vector
  start = v.new(0_f32, 1_f32, 0_f32)
  part = BindingPhysics3::ColliderPart.new(:sphere, v.new(0.5_f32, 0_f32, 0_f32))
  actor << BindingScene3::BodyDescription.new(:dynamic, start, [part])
  sensor = sim.sphere(:fixed, 2_f32, at: start, sensor: true)
  manual.sphere(:fixed, 2_f32, at: start, sensor: true)
  unrelated = sim.sphere(:fixed, 1_f32, at: v.new(40_f32, 0_f32, 0_f32))
  manual.sphere(:fixed, 1_f32, at: v.new(40_f32, 0_f32, 0_f32))
  floor = sim.box(:fixed, v.new(4_f32, 0.5_f32, 4_f32), at: v.new(0_f32, -1_f32, 0_f32))
  manual.box(:fixed, v.new(4_f32, 0.5_f32, 4_f32), at: v.new(0_f32, -1_f32, 0_f32))
  body = manual.compound(:dynamic, [part], at: start)
  floor_node = ecs.create(root)
  floor_node << BindingScene3::BodyBinding.new(floor)
  zone << BindingScene3::BodyBinding.new(sensor)
  binding = BindingScene3::Simulation.new(root, sim, units_per_meter: 10_f32)
  frame = binding.update
  handle = binding.body?(actor).not_nil!
  manual.step
  frame.pose(handle).should eq(manual.pose(body))
  binding.triggers.map { |event| {event.first, event.second} }.should contain({zone, actor})
  first_registration = binding.bind(ecs.schedule)
  registration = binding.bind(ecs.schedule)
  first_registration.closed?.should be_true
  wrong_clock = Garnet::World.new(fixed_seconds: sim.seconds * 2).schedule
  expect_raises(ArgumentError, /timesteps/) { binding.bind(wrong_clock) }
  hit_floor = false
  90.times do
    ecs.schedule.advance(sim.seconds)
    hit_floor ||= binding.contacts.any? { |event| {event.first, event.second}.includes?(floor_node) && {event.first, event.second}.includes?(actor) }
    manual.step
    sim.pose(handle).should eq(manual.pose(body))
  end
  hit_floor.should be_true
  sim.pose(handle).position.y.should be < start.y
  registration.close
  sim.velocity(handle, v.new(0_f32, 1_f32, 0_f32))
  before = sim.pose(handle)
  ecs.schedule.advance(sim.seconds)
  sim.pose(handle).should eq(before)
  root.kill!
  binding.update.pose?(handle).should be_nil
  binding.triggers.any? do |event|
    event.first.same?(zone) && event.second.same?(actor) && !event.contact.began?
  end.should be_true
  sim.pose(sensor).position.should eq(start)
  sim.pose(unrelated).position.should eq(v.new(40_f32, 0_f32, 0_f32))
  registration = binding.bind(ecs.schedule)
  binding.close
  binding.close
  binding.closed?.should be_true
  registration.closed?.should be_true
  expect_raises(BindingPhysics3::Error, "binding is closed") { binding.update }
  expect_raises(BindingPhysics3::Error, "binding is closed") { binding.bind(ecs.schedule) }
  BindingPhysics3::Error.new.should be_a(Garnet::Error)
ensure
  sim.try &.close
  manual.try &.close
end

it "drives explicit parent-local translation targets in scene units" do
  sim = BindingPhysics3::World.new
  ecs = Garnet::World.new
  root = ecs.create
  node = ecs.create(root)
  v = BindingPhysics3::Vector
  body = sim.sphere(:kinematic, 0.5_f32)
  root << Garnet::Scene::Components::Transform3D.new(position: v.new(0_f32, 20_f32, 0_f32))
  node << BindingScene3::BodyBinding.new(body)
  node << BindingScene3::KinematicTarget.new(v.new(0_f32, 5_f32, 0_f32))
  binding = BindingScene3::Simulation.new(root, sim, units_per_meter: 10_f32)
  2.times { binding.update }
  sim.pose(body).position.y.should be_close(0.5_f32, 1e-5)
  Garnet::Scene.new.world_transform_3d(node).transform(0_f32, 0_f32, 0_f32)[1].should be_close(25_f32, 1e-5)
  binding.close
  sim.pose(body).position.y.should be_close(0.5_f32, 1e-5)
ensure
  sim.try &.close
end

it "rejects borrowing a binding-owned handle before it can be retired" do
  sim = BindingPhysics3::World.new
  ecs = Garnet::World.new
  root = ecs.create
  node = ecs.create(root)
  v = BindingPhysics3::Vector
  origin = v.new
  part = BindingPhysics3::ColliderPart.new(:sphere, v.new(1_f32, 0_f32, 0_f32))
  node << BindingScene3::BodyDescription.new(:dynamic, origin, [part])
  binding = BindingScene3::Simulation.new(root, sim)
  binding.update
  body = binding.body?(node).not_nil!
  node.delete(BindingScene3::BodyDescription)
  node << BindingScene3::BodyBinding.new(body)
  expect_raises(ArgumentError, /owned/) { binding.update }
  sim.pose(body)
  replacement = sim.sphere(:fixed, 1_f32)
  node << BindingScene3::BodyBinding.new(replacement)
  binding.update.pose?(body).should be_nil
  binding.close
  sim.pose(replacement).position.should eq(origin)
ensure
  sim.try &.close
end

it "drives kinematic orientation targets and maps impacts to entities" do
  sim = BindingPhysics3::World.new
  ecs = Garnet::World.new
  root = ecs.create
  jeep = ecs.create(root)
  crate = ecs.create(root)
  v = BindingPhysics3::Vector
  up = v.new(0_f32, 1_f32, 0_f32)
  body = sim.box(:kinematic, v.new(1_f32, 0.5_f32, 0.5_f32), at: v.new(-3_f32, 0_f32, 0_f32))
  sim.impact_threshold(body, 0.01_f32)
  jeep << BindingScene3::BodyBinding.new(body)
  part = BindingPhysics3::ColliderPart.new(:box, v.new(0.4_f32, 0.4_f32, 0.4_f32))
  crate << BindingScene3::BodyDescription.new(:dynamic, v.new(0_f32, 0_f32, 0_f32), [part])
  binding = BindingScene3::Simulation.new(root, sim)
  impacts = [] of BindingScene3::EntityContact
  20.times do |i|
    turn = Garnet::Math::Quaternion.axis_angle(up, 0.05_f32 * (i + 1))
    jeep << BindingScene3::KinematicTarget.new(v.new(-3_f32 + 0.25_f32 * (i + 1), 0_f32, 0_f32), turn)
    binding.update
    impacts.concat(binding.impacts)
  end
  q = sim.pose(body).orientation
  expected = Garnet::Math::Quaternion.axis_angle(up, 1_f32)
  (q.x * expected.x + q.y * expected.y + q.z * expected.z + q.w * expected.w).abs.should be_close(1_f32, 1e-3_f32)
  hit = impacts.first
  {hit.first, hit.second}.should eq({jeep, crate})
  hit.contact.impulse.should be > 0_f32
  binding.close
ensure
  sim.try &.close
end
