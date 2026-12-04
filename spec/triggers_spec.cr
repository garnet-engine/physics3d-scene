require "spec"
require "../src/garnet-physics3d-scene/scene_data"
require "garnet-scene-data/standard_3d"

private alias PS3 = Garnet::Physics3D::Scene
private alias SD = Garnet::SceneData
private alias V3 = Garnet::Math::Vec3
private alias SC = Garnet::Scene::Components

module TriggerSpec
  class_property log = [] of String

  @[SD::Action(slot: SD::Triggers::EVENT, id: "trigger_spec.note", version: 1)]
  struct Note
    include SD::Authored

    @[SD::Property]
    getter text : String = ""

    def initialize(@text = "")
    end

    def call(event : SD::TriggerEvent) : Nil
      TriggerSpec.log << "#{event.phase.to_s.downcase}:#{event.zone_id}:#{text}:#{event.actor.try { |actor| event.instance.try(&.node_id?(actor)) || actor.name? } || "-"}"
    end
  end
end

private def note(text : String)
  {"id" => "trigger_spec.note", "version" => 1, "values" => {"text" => text}}
end

private def zone_node(id, x, values)
  {
    "id"         => id,
    "components" => [
      {"type" => "garnet.transform3d", "version" => 1, "values" => {"x" => x, "y" => 0.0, "z" => 0.0}},
      {"type" => "garnet.trigger_zone", "version" => 1, "values" => values},
    ],
  }
end

private def actor_node(id, x, tag = "player")
  {
    "id"         => id,
    "name"       => id,
    "components" => [
      {"type" => "garnet.transform3d", "version" => 1, "values" => {"x" => x, "y" => 0.0, "z" => 0.0}},
      {"type" => "garnet.trigger_actor", "version" => 1, "values" => {"tag" => tag, "interact_key" => "e"}},
    ],
  }
end

# A world running physics and triggers on *children*, with the instance
# active. Returns the world and the instance.
private def trigger_world(children) : Tuple(Garnet::World, SD::Instance)
  TriggerSpec.log.clear
  world = Garnet::World.new(fixed_seconds: 1_f32 / 60)
  world.add_plugin(Garnet::Input::Plugin.new)
  world.add_plugin(PS3::Plugin.new)
  world.add_plugin(PS3::TriggersPlugin.new)
  registry = SD::Registry.new
  SD::Standard3D.register(registry)
  registry.register_all(TriggerSpec)
  instance = registry.build({"version" => 1, "root" => {"id" => "root", "children" => children}}.to_json)
  world.adopt(instance.root)
  world.add_resource(SD::ActiveScene.new(instance))
  {world, instance}
end

# Runs enough frames for a fixed step and the trigger update after it.
private def settle(world : Garnet::World) : Nil
  3.times { world.frame(1_f32 / 60) }
end

private def move(entity : Garnet::Entity, x) : Nil
  entity << SC::Transform3D.new(x.to_f32, 0_f32, 0_f32)
end

private def press_e(world : Garnet::World) : Nil
  devices = world.resource(Garnet::Input::Devices)
  devices.key(Garnet::Input::Key::E, Garnet::Input::Transition::Press)
  world.frame(1_f32 / 60)
  devices.key(Garnet::Input::Key::E, Garnet::Input::Transition::Release)
  world.frame(1_f32 / 60)
end

describe Garnet::Physics3D::Scene::TriggersPlugin do
  it "fires enter, interact and exit as an actor walks through a zone" do
    world, instance = trigger_world([
      zone_node("campfire", 0.0, {"radius" => 2.0, "tag" => "fire",
                                  "on_enter" => note("in"), "on_exit" => note("out"), "on_interact" => note("use")}),
      actor_node("hero", 5.0),
    ])
    plugin = world.plugin(PS3::TriggersPlugin)
    settle(world)
    TriggerSpec.log.should be_empty

    move(instance["hero"], 1.5)
    settle(world)
    TriggerSpec.log.should eq(["enter:campfire:in:hero"])
    plugin.inside?("campfire").should be_true
    plugin.inside?("campfire", actor: instance["hero"]).should be_true

    # Staying inside doesn't fire again.
    move(instance["hero"], 1.0)
    settle(world)
    TriggerSpec.log.size.should eq(1)

    press_e(world)
    TriggerSpec.log.last.should eq("interact:campfire:use:hero")

    move(instance["hero"], 6.0)
    settle(world)
    TriggerSpec.log.last.should eq("exit:campfire:out:hero")
    plugin.inside?("campfire").should be_false
    world.close
  end

  it "honours once, actor tags and the enabled flag" do
    world, instance = trigger_world([
      zone_node("shrine", 0.0, {"radius" => 2.0, "once" => true, "on_enter" => note("blessed")}),
      zone_node("gate", 20.0, {"radius" => 2.0, "actor_tag" => "guard", "on_enter" => note("open")}),
      zone_node("trap", 40.0, {"shape" => "box", "size" => [2.0, 2.0, 2.0], "on_enter" => note("snap"), "on_exit" => note("reset")}),
      actor_node("hero", 10.0),
    ])
    hero = instance["hero"]
    settle(world)

    2.times do
      move(hero, 0.5)
      settle(world)
      move(hero, 10.0)
      settle(world)
    end
    TriggerSpec.log.should eq(["enter:shrine:blessed:hero"])

    move(hero, 20.0)
    settle(world)
    TriggerSpec.log.size.should eq(1)

    move(hero, 40.5)
    settle(world)
    TriggerSpec.log.last.should eq("enter:trap:snap:hero")
    trap = instance["trap"]
    trap << trap[SD::TriggerZone].copy_with(enabled: false)
    settle(world)
    TriggerSpec.log.last.should eq("exit:trap:reset:hero")
    trap << trap[SD::TriggerZone].copy_with(enabled: true)
    settle(world)
    TriggerSpec.log.last.should eq("enter:trap:snap:hero")

    # Resizing a zone around an actor doesn't fire anything.
    fired = TriggerSpec.log.size
    trap << trap[SD::TriggerZone].copy_with(size: V3.new(3_f32, 3_f32, 3_f32))
    settle(world)
    TriggerSpec.log.size.should eq(fired)
    world.plugin(PS3::TriggersPlugin).inside?("trap").should be_true
    world.close
  end

  it "detects actors through their own colliders, including a part beneath a RigidBody" do
    world, instance = trigger_world([zone_node("pad", 0.0, {"radius" => 1.0, "on_enter" => note("hit")})])
    cart = world.spawn(SC::Transform3D.new(10_f32, 0_f32, 0_f32), PS3::RigidBody.new(:kinematic), SD::TriggerActor.new("player"),
      Garnet::Name.new("cart"))
    world.spawn(SC::Transform3D.new(3_f32, 0_f32, 0_f32), PS3::Collider.sphere(0.5), parent: cart)
    settle(world)
    world.plugin(PS3::TriggersPlugin).zone_body?(instance["pad"]).should_not be_nil
    # The cart's part three units ahead reaches the pad first.
    cart << SC::Transform3D.new(-2.5_f32, 0_f32, 0_f32)
    settle(world)
    TriggerSpec.log.should eq(["enter:pad:hit:cart"])
    world.close
  end

  it "names runtime zones by entity id and drops removed zones without exit" do
    world, instance = trigger_world([actor_node("hero", 0.0)])
    zone = world.spawn(SC::Transform3D.new(0_f32, 0_f32, 0_f32),
      SD::TriggerZone.new(radius: 2_f32, on_enter: nil, on_exit: nil))
    settle(world)
    plugin = world.plugin(PS3::TriggersPlugin)
    plugin.inside?("entity:#{zone.id}", actor: instance["hero"]).should be_true
    world.destroy(zone)
    settle(world)
    plugin.inside?("entity:#{zone.id}").should be_false
    TriggerSpec.log.should be_empty
    world.close
  end
end
