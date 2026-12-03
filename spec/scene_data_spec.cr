require "spec"
require "../src/garnet-physics3d-scene/scene_data"

private alias PS3 = Garnet::Physics3D::Scene

private def collider_document(components) : String
  {
    "version" => 1,
    "root"    => {
      "id" => "root", "name" => "Root", "components" => [] of String,
      "children" => [{"id" => "post", "name" => "Post", "components" => components}],
    },
  }.to_json
end

describe "garnet.collider3d scene data" do
  it "loads version 1 Collider3D values as physics colliders" do
    registry = Garnet::SceneData::Registry.new
    PS3.register(registry)
    source = collider_document([
      {"type" => "garnet.collider3d", "version" => 1, "values" => {"shape" => "cylinder", "radius" => 0.35, "height" => 2.2, "solid" => false, "tag" => "lamp"}},
    ])
    document = Garnet::SceneData::Document.new(registry, source)
    collider = document.preview["post"][PS3::Collider]
    collider.shape.cylinder?.should be_true
    collider.radius.should be_close(0.35_f32, 1e-6_f32)
    collider.height.should be_close(2.2_f32, 1e-6_f32)
    collider.sensor?.should be_true
    collider.tag.should eq("lamp")
    # Omitted values keep version 1's defaults.
    collider.half_extents.should eq(Garnet::Math::Vec3.new(1_f32, 1_f32, 1_f32))
  end

  it "keeps a solid version 1 collider solid and builds rigid bodies and hulls" do
    registry = Garnet::SceneData::Registry.new
    PS3.register(registry)
    points = [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]]
    source = collider_document([
      {"type" => "garnet.collider3d", "version" => 2, "values" => {"shape" => "convex_hull", "points" => points, "category" => 2, "mask" => 5}},
      {"type" => "garnet.rigid_body3d", "version" => 1, "values" => {"motion" => "kinematic"}},
    ])
    entity = Garnet::SceneData::Document.new(registry, source).preview["post"]
    collider = entity[PS3::Collider]
    collider.shape.convex_hull?.should be_true
    collider.points.size.should eq(4)
    collider.category.should eq(2_u32)
    collider.mask.should eq(5_u32)
    entity[PS3::RigidBody].kind.kinematic?.should be_true

    solid = collider_document([{"type" => "garnet.collider3d", "version" => 1, "values" => {"shape" => "box", "solid" => true}}])
    Garnet::SceneData::Document.new(registry, solid).preview["post"][PS3::Collider].sensor?.should be_false
  end

  it "creates bodies for loaded documents through the plugin" do
    world = Garnet::World.new(fixed_seconds: 1_f32 / 60)
    world.add_plugin(PS3::SchemaPlugin.new)
    plugin = world.add_plugin(PS3::Plugin.new)
    registry = world.resource(Garnet::SceneData::Registry)
    source = collider_document([{"type" => "garnet.collider3d", "version" => 1, "values" => {"shape" => "box"}}])
    document = Garnet::SceneData::Document.new(registry, source)
    world.adopt(document.preview.root)
    plugin.body?(document.preview["post"]).should_not be_nil
    world.close
  end
end
