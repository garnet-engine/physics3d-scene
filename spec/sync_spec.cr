require "spec"
require "../src/garnet-physics3d-scene"

it "publishes local 3D body poses into the ordinary ECS hierarchy" do
  native = Garnet::Physics3D::World.new
  world = Garnet::World.new
  scene = Garnet::Scene.new
  container = world.create
  node = world.create(container)
  t = Garnet::Scene::Components::Transform3D
  v = Garnet::Math::Vec3
  container << t.new(position: v.new(8_f32, 0_f32, 0_f32))
  body = native.sphere(:fixed, 1_f32, at: v.new(1_f32, 2_f32, 3_f32))
  node << Garnet::Physics3D::Scene::BodyBinding.new(body)
  Garnet::Physics3D::Scene.sync(container, native)
  scene.world_transform_3d(node).transform(0_f32, 0_f32, 0_f32).should eq({9_f32, 2_f32, 3_f32, 1_f32})
ensure
  native.try &.close
end

it "publishes a captured 3D frame after the native world closes" do
  native = Garnet::Physics3D::World.new
  root = Garnet::Entity.new
  node = Garnet::Entity.new
  root << node
  body = native.sphere(:dynamic, 1_f32)
  node << Garnet::Physics3D::Scene::BodyBinding.new(body)
  frame = native.step
  native.close
  Garnet::Physics3D::Scene.sync(root, frame)
  node[Garnet::Scene::Components::Pose3D].matrix.should eq(frame.pose(body).matrix)
ensure
  native.try &.close
end

it "keeps an authored Transform3D as a visual offset from the published Pose3D" do
  native = Garnet::Physics3D::World.new
  world = Garnet::World.new
  container = world.create
  node = world.create(container)
  v = Garnet::Math::Vec3
  node << Garnet::Scene::Components::Transform3D.new(position: v.new(0_f32, 1_f32, 0_f32))
  body = native.sphere(:static, 1_f32, at: v.new(4_f32, 0_f32, 0_f32))
  node << Garnet::Physics3D::Scene::BodyBinding.new(body)
  Garnet::Physics3D::Scene.sync(container, native)
  node[Garnet::Scene::Components::Transform3D].matrix[1, 3].should eq(1_f32)
  Garnet::Scene.new.world_transform_3d(node).transform(0_f32, 0_f32, 0_f32).should eq({4_f32, 1_f32, 0_f32, 1_f32})
ensure
  native.try &.close
end
