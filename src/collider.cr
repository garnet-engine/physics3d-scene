module Garnet::Physics3D::Scene
  # An authored collision shape on an entity, simulated as a physics body.
  #
  # With `Plugin` installed the body follows the entity: it's created at the
  # entity's world transform, with its shape scaled by the transform's scale.
  # Without a `RigidBody` the body is static and moves when the entity moves;
  # a kinematic `RigidBody` is driven toward the entity's transform each
  # step, pushing dynamic bodies; a dynamic one is simulated and the plugin
  # writes the entity's `Scene::Components::Pose3D`.
  #
  # Several colliders can make one body: put a `RigidBody` on an entity
  # and `Collider`s on it and on entities beneath it (down to the next
  # `RigidBody`). Each child collider sits at its entity's transform
  # relative to the body's entity, keeps its own sensor flag, layers and
  # material, and is named in trigger events (`TriggerEntered#sensor`).
  # Colliders without a `RigidBody` above them are each their own static
  # body.
  #
  # A `ConvexHull` can take its points from a mesh asset instead: set
  # `mesh` to the asset id and leave `points` empty. The `MeshHulls` world
  # resource loads and caches the hull.
  #
  # Sizes and `offset` are in the entity's local scene units. A `sensor?`
  # collider reports `TriggerEntered` and `TriggerExited` and doesn't block.
  # `category` and `mask` are collision layer bits. `tag` is free-form, for
  # game code to tell colliders apart.
  #
  # ```
  # world.spawn(Transform3D.new(position: V.new(4, 0, 0)), S::Collider.box(1, 2, 1))
  # world.spawn(Transform3D.new, S::Collider.sphere(0.5), S::RigidBody.new(:dynamic))
  # ```
  struct Collider < Garnet::Component
    enum Shape
      Box
      Sphere
      Capsule
      Cylinder
      Cone
      ConvexHull
      TriangleMesh

      # Whether the shape's footprint is round in X and Z.
      def round? : Bool
        sphere? || capsule? || cylinder? || cone?
      end
    end

    getter shape : Shape
    # Half extents of a `Box`.
    getter half_extents : Vector
    # Radius of a sphere, capsule, cylinder or cone.
    getter radius : Float32
    # Total height of a capsule (caps included), cylinder or cone.
    getter height : Float32
    # Center of the shape in the entity's local space.
    getter offset : Vector
    # Vertices of a `ConvexHull` or `TriangleMesh`.
    getter points : Array(Vector)
    # Triangle corners of a `TriangleMesh`, three per triangle.
    getter indices : Array(UInt32)
    # Asset id of a mesh whose convex hull a `ConvexHull` uses when it has
    # no `points`.
    getter mesh : String
    getter? sensor : Bool
    getter category : UInt32
    getter mask : UInt32
    getter tag : String
    getter friction : Float32
    getter restitution : Float32
    getter density : Float32

    def initialize(@shape : Shape = Shape::Box, @half_extents : Vector = Vector.new(0.5_f32, 0.5_f32, 0.5_f32),
                   @radius : Float32 = 0.5_f32, @height : Float32 = 1_f32, @offset : Vector = Vector.new,
                   points : Indexable(Vector) = [] of Vector, indices : Indexable(UInt32) = [] of UInt32, *,
                   @sensor : Bool = false, category : Int = ALL_BITS, mask : Int = ALL_BITS, @tag : String = "",
                   @friction : Float32 = 0.5_f32, @restitution : Float32 = 0_f32, @density : Float32 = 1_f32,
                   @mesh : String = "")
      @points = points.to_a
      @indices = indices.to_a
      @category, @mask = Physics3D.bits(category), Physics3D.bits(mask)
    end

    # A box with half extents *hx*, *hy* and *hz*.
    def self.box(hx : Number, hy : Number, hz : Number, *, offset : Vector = Vector.new, sensor : Bool = false,
                 category : Int = ALL_BITS, mask : Int = ALL_BITS, tag : String = "") : self
      new(:box, Vector.new(hx.to_f32, hy.to_f32, hz.to_f32), offset: offset, sensor: sensor, category: category, mask: mask, tag: tag)
    end

    # A sphere of *radius*.
    def self.sphere(radius : Number, *, offset : Vector = Vector.new, sensor : Bool = false,
                    category : Int = ALL_BITS, mask : Int = ALL_BITS, tag : String = "") : self
      new(:sphere, radius: radius.to_f32, offset: offset, sensor: sensor, category: category, mask: mask, tag: tag)
    end

    # A Y-aligned cylinder of *radius* and total *height*, centered on the offset.
    def self.cylinder(radius : Number, height : Number, *, offset : Vector = Vector.new, sensor : Bool = false,
                      category : Int = ALL_BITS, mask : Int = ALL_BITS, tag : String = "") : self
      new(:cylinder, radius: radius.to_f32, height: height.to_f32, offset: offset, sensor: sensor, category: category, mask: mask, tag: tag)
    end

    # A Y-aligned capsule of *radius* and total *height*, caps included.
    def self.capsule(radius : Number, height : Number, *, offset : Vector = Vector.new, sensor : Bool = false,
                     category : Int = ALL_BITS, mask : Int = ALL_BITS, tag : String = "") : self
      new(:capsule, radius: radius.to_f32, height: height.to_f32, offset: offset, sensor: sensor, category: category, mask: mask, tag: tag)
    end

    # The convex hull of *points*.
    def self.convex_hull(points : Indexable(Vector), *, offset : Vector = Vector.new, sensor : Bool = false,
                         category : Int = ALL_BITS, mask : Int = ALL_BITS, tag : String = "") : self
      new(:convex_hull, offset: offset, points: points, sensor: sensor, category: category, mask: mask, tag: tag)
    end

    # The convex hull of the mesh asset *mesh*, loaded through the World's
    # `MeshHulls` resource.
    def self.mesh_hull(mesh : String, *, offset : Vector = Vector.new, sensor : Bool = false,
                       category : Int = ALL_BITS, mask : Int = ALL_BITS, tag : String = "") : self
      new(:convex_hull, offset: offset, sensor: sensor, category: category, mask: mask, tag: tag, mesh: mesh)
    end

    # This collider with *points* in place of its own, as built from a mesh.
    def with_points(points : Indexable(Vector)) : self
      Collider.new(@shape, @half_extents, @radius, @height, @offset, points, @indices, sensor: @sensor,
        category: @category, mask: @mask, tag: @tag, friction: @friction, restitution: @restitution,
        density: @density, mesh: @mesh)
    end

    # A triangle mesh. Best on static or kinematic bodies.
    def self.triangle_mesh(points : Indexable(Vector), indices : Indexable(UInt32), *, offset : Vector = Vector.new,
                           category : Int = ALL_BITS, mask : Int = ALL_BITS, tag : String = "") : self
      new(:triangle_mesh, offset: offset, points: points, indices: indices, category: category, mask: mask, tag: tag)
    end

    # The physics part for an entity whose world scale is *scale*, converted
    # to meters with *units_per_meter*.
    def part(scale : Vector, units_per_meter : Float32) : ColliderPart
      meters = 1_f32 / units_per_meter
      across = {scale.x.abs, scale.z.abs}.max
      offset = Vector.new(@offset.x * scale.x, @offset.y * scale.y, @offset.z * scale.z) * meters
      case @shape
      in .box?
        ColliderPart.new(:box, Vector.new(@half_extents.x * scale.x.abs, @half_extents.y * scale.y.abs, @half_extents.z * scale.z.abs) * meters, offset)
      in .sphere?
        ColliderPart.new(:sphere, Vector.new(@radius * {across, scale.y.abs}.max * meters, 0_f32, 0_f32), offset)
      in .capsule?
        radius = @radius * across
        half = {@height * scale.y.abs * 0.5_f32 - radius, 0.001_f32}.max
        ColliderPart.new(:capsule, Vector.new(half, radius, 0_f32) * meters, offset)
      in .cylinder?
        ColliderPart.new(:cylinder, Vector.new(@height * scale.y.abs * 0.5_f32, @radius * across, 0_f32) * meters, offset)
      in .cone?
        ColliderPart.new(:cone, Vector.new(@height * scale.y.abs * 0.5_f32, @radius * across, 0_f32) * meters, offset)
      in .convex_hull?
        ColliderPart.convex_hull(scaled_points(scale, meters), offset: offset)
      in .triangle_mesh?
        ColliderPart.triangle_mesh(scaled_points(scale, meters), @indices, offset: offset)
      end
    end

    private def scaled_points(scale : Vector, meters : Float32) : Array(Vector)
      @points.map { |point| Vector.new(point.x * scale.x, point.y * scale.y, point.z * scale.z) * meters }
    end
  end

  # Makes an entity's `Collider`, and the `Collider`s beneath it, one
  # kinematic or dynamic body. Without one each collider is a static body.
  #
  # Damping, gravity scale and continuous collision detection (`ccd?`) apply
  # to dynamic bodies.
  struct RigidBody < Garnet::Component
    getter kind : BodyKind
    getter linear_damping : Float32
    getter angular_damping : Float32
    getter gravity_scale : Float32
    getter? ccd : Bool

    def initialize(@kind : BodyKind = BodyKind::Dynamic, *, @linear_damping : Float32 = 0_f32,
                   @angular_damping : Float32 = 0_f32, @gravity_scale : Float32 = 1_f32, @ccd : Bool = false)
    end
  end
end

module Garnet::Physics3D::Scene
  # Loads the convex hulls of mesh assets for `Collider`s with a `mesh`, as
  # a World resource.
  #
  # *source* returns a mesh asset's vertex positions in its model space, or
  # `nil` when it can't load the asset. Each asset is loaded once: its
  # points are reduced to the hull's vertices (`Physics3D.hull_points`) and
  # kept for the life of the resource, so many colliders on one mesh cost
  # one load. `Plugin.new(mesh_points: ...)` installs one; `garnet-engine`'s
  # `DefaultPlugins` passes a source reading glTF models from the project's
  # asset roots.
  #
  # ```
  # world.add_resource(S::MeshHulls.new(->(asset : String) { load_positions(asset) }))
  # world.spawn(Transform3D.new, S::Collider.mesh_hull("props/rock.glb"))
  # ```
  class MeshHulls
    alias Source = Proc(String, Array(Vector)?)

    @hulls = {} of String => Array(Vector)?

    def initialize(@source : Source)
    end

    # The hull vertices of *mesh*, or `nil` when it can't be loaded or is
    # flat or degenerate.
    def points?(mesh : String) : Array(Vector)?
      return @hulls[mesh] if @hulls.has_key?(mesh)
      points = @source.call(mesh).try { |positions| Physics3D.hull_points(positions) }
      @hulls[mesh] = points.try { |hull| hull.empty? ? nil : hull }
    end

    # Forgets the cached hull of *mesh* (or every hull), so it is loaded
    # again, after the asset changed.
    def forget(mesh : String? = nil) : Nil
      mesh ? @hulls.delete(mesh) : @hulls.clear
    end
  end
end
