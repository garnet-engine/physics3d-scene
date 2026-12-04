require "../garnet-physics3d-scene"
require "garnet-scene-data"

module Garnet::Physics3D::Scene
  # Scene document schemas for physics colliders and rigid bodies.
  #
  # Require `garnet-physics3d-scene/scene_data` in a project that loads scene
  # documents (it needs `garnet-scene-data`). `SceneData::SchemaPlugin` and
  # the editor then register these schemas, and `Garnet::DefaultPlugins`
  # installs `Plugin`.
  module Authoring
    alias V = Garnet::Math::Vec3

    # The authored form of `Collider`. Version 1 was the lightweight
    # `Garnet::Scene::Components::Collider3D`; its documents load unchanged,
    # with `solid: false` becoming `sensor: true`.
    @[Garnet::SceneData::Component(id: "garnet.collider3d", version: 2, label: "Collider 3D", category: "Physics",
      description: "Physics collision shape: static unless a Rigid Body 3D makes it kinematic or dynamic")]
    struct Collider3D
      include Garnet::SceneData::Authored

      @[Garnet::SceneData::Property(label: "Shape")]
      getter shape : Collider::Shape = Collider::Shape::Box

      @[Garnet::SceneData::Property(label: "Half Extents")]
      getter half_extents : V = V.new(1_f32, 1_f32, 1_f32)

      @[Garnet::SceneData::Property(min: 0.001, max: 1000.0, label: "Radius")]
      getter radius : Float32 = 1_f32

      @[Garnet::SceneData::Property(min: 0.001, max: 1000.0, label: "Height")]
      getter height : Float32 = 2_f32

      @[Garnet::SceneData::Property(label: "Offset")]
      getter offset : V = V.new

      @[Garnet::SceneData::Property(label: "Points")]
      getter points : Array(V) = [] of V

      @[Garnet::SceneData::Property(label: "Triangle Indices")]
      getter indices : Array(Int32) = [] of Int32

      # A mesh asset whose convex hull a Convex Hull shape uses when it has
      # no points.
      @[Garnet::SceneData::Property(asset: "model", label: "Hull Mesh")]
      getter mesh : String? = nil

      @[Garnet::SceneData::Property(label: "Sensor")]
      getter? sensor : Bool = false

      @[Garnet::SceneData::Property(min: 0.0, max: 4294967295.0, label: "Category Bits")]
      getter category : Int64 = UInt32::MAX.to_i64

      @[Garnet::SceneData::Property(min: 0.0, max: 4294967295.0, label: "Mask Bits")]
      getter mask : Int64 = UInt32::MAX.to_i64

      @[Garnet::SceneData::Property(label: "Tag")]
      getter tag : String = ""

      @[Garnet::SceneData::Property(min: 0.0, max: 10.0, label: "Friction")]
      getter friction : Float32 = 0.5_f32

      @[Garnet::SceneData::Property(min: 0.0, max: 1.0, label: "Restitution")]
      getter restitution : Float32 = 0_f32

      @[Garnet::SceneData::Property(min: 0.001, max: 100000.0, label: "Density")]
      getter density : Float32 = 1_f32

      def initialize(@shape = Collider::Shape::Box, @half_extents = V.new(1_f32, 1_f32, 1_f32), @radius = 1_f32,
                     @height = 2_f32, @offset = V.new, @points = [] of V, @indices = [] of Int32, @sensor = false,
                     @category = UInt32::MAX.to_i64, @mask = UInt32::MAX.to_i64, @tag = "", @friction = 0.5_f32,
                     @restitution = 0_f32, @density = 1_f32, @mesh = nil)
      end

      def component : Collider
        Collider.new(shape, half_extents, radius, height, offset, points, indices.map(&.to_u32),
          sensor: sensor?, category: category, mask: mask, tag: tag, friction: friction,
          restitution: restitution, density: density, mesh: mesh || "")
      end
    end

    # How an authored `RigidBody` moves.
    enum Motion
      Kinematic
      Dynamic
    end

    # The authored form of `RigidBody`.
    @[Garnet::SceneData::Component(id: "garnet.rigid_body3d", version: 1, label: "Rigid Body 3D", category: "Physics",
      description: "Makes the entity's Collider 3D, and those on entities beneath it, one kinematic (follows the transform) or dynamic (simulated) body")]
    struct RigidBody3D
      include Garnet::SceneData::Authored

      @[Garnet::SceneData::Property(label: "Motion")]
      getter motion : Motion = Motion::Dynamic

      @[Garnet::SceneData::Property(min: 0.0, max: 100.0, label: "Linear Damping")]
      getter linear_damping : Float32 = 0_f32

      @[Garnet::SceneData::Property(min: 0.0, max: 100.0, label: "Angular Damping")]
      getter angular_damping : Float32 = 0_f32

      @[Garnet::SceneData::Property(min: -10.0, max: 10.0, label: "Gravity Scale")]
      getter gravity_scale : Float32 = 1_f32

      @[Garnet::SceneData::Property(label: "Continuous Collision")]
      getter? ccd : Bool = false

      def initialize(@motion = Motion::Dynamic, @linear_damping = 0_f32, @angular_damping = 0_f32,
                     @gravity_scale = 1_f32, @ccd = false)
      end

      def component : RigidBody
        RigidBody.new(motion.kinematic? ? BodyKind::Kinematic : BodyKind::Dynamic, linear_damping: linear_damping,
          angular_damping: angular_damping, gravity_scale: gravity_scale, ccd: ccd?)
      end
    end
  end

  # Registers `garnet.collider3d` (version 2, upgrading version 1 documents)
  # and `garnet.rigid_body3d` on *registry*.
  def self.register(registry : Garnet::SceneData::Registry) : Nil
    unless registry.schema?("garnet.collider3d")
      registry.register(Authoring::Collider3D, Collider, live: true, &.component)
      registry.migrate("garnet.collider3d", 1) { |values| upgrade_collider(values) }
      registry.migrate_override("garnet.collider3d", 1) { |values| upgrade_collider(values) }
    end
    unless registry.schema?("garnet.rigid_body3d")
      registry.register(Authoring::RigidBody3D, RigidBody, live: true, &.component)
    end
  end

  # Version 1 (`Scene::Components::Collider3D`) to 2: `solid` becomes `sensor`.
  private def self.upgrade_collider(values : Garnet::SceneData::Registry::Values) : Garnet::SceneData::Registry::Values
    upgraded = values.dup
    if solid = upgraded.delete("solid")
      upgraded["sensor"] = JSON::Any.new(solid.as_bool? == false)
    end
    upgraded
  end

  # Registers the physics schemas in the World's `SceneData::Registry`.
  class SchemaPlugin
    include Garnet::Plugin

    def build(world : Garnet::World) : Nil
      Scene.register(world.resource(Garnet::SceneData::Registry) { Garnet::SceneData::Registry.new })
    end
  end
end

require "./triggers"
