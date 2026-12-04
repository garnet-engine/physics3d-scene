module Garnet::Physics3D::Scene
  # Answers `Garnet::Scene::CollisionWorld3D` movement queries from the
  # plugin's physics worlds, so characters, cameras and behavior agents
  # collide with the same colliders as simulated bodies.
  #
  # Queries use the default world, or the `Space` of the ignored entity.
  # Every solid body counts, sensors don't. Footprints, for work off the
  # World such as foliage scattering, come from `Collider` entities.
  class Obstacles < Garnet::Scene::Obstacles3D
    def initialize(@plugin : Plugin)
    end

    def blocked?(world : Garnet::World, x : Float32, z : Float32, radius : Float32, *,
                 above : Float32? = nil, ignore : Garnet::Entity? = nil) : Bool
      physics, exclude = target(ignore)
      meters = 1_f32 / @plugin.units_per_meter
      physics.column_blocked?(x * meters, z * meters, radius * meters,
        bottom: above.try(&.*(meters)) || -World::COLUMN_REACH, exclude: exclude)
    end

    def resolve_xz(world : Garnet::World, x : Float32, z : Float32, radius : Float32, *,
                   above : Float32? = nil, ignore : Garnet::Entity? = nil,
                   iterations : Int32 = 3) : Tuple(Float32, Float32)
      physics, exclude = target(ignore)
      meters = 1_f32 / @plugin.units_per_meter
      rx, rz = physics.resolve_column(x * meters, z * meters, radius * meters,
        bottom: above.try(&.*(meters)) || -World::COLUMN_REACH, exclude: exclude, iterations: iterations)
      {rx * @plugin.units_per_meter, rz * @plugin.units_per_meter}
    end

    # Gap kept between a moving character and what it touches, in meters.
    MARGIN = 0.01_f32

    # Moves the character capsule with Rapier's kinematic character
    # controller (`Physics3D::World#move_shape`): it slides along walls,
    # climbs slopes up to 45 degrees, steps onto colliders up to *step*
    # high, and, standing on a collider, follows it down within *step*.
    # Sensors and *ignore*'s own body don't block. Returns the new feet
    # position and whether they rest on a collider.
    def move(world : Garnet::World, feet : Garnet::Math::Vec3, delta : Garnet::Math::Vec3, radius : Float32,
             height : Float32, *, step : Float32, ignore : Garnet::Entity? = nil) : Tuple(Garnet::Math::Vec3, Bool)
      physics, exclude = target(ignore)
      meters = 1_f32 / @plugin.units_per_meter
      r = radius * meters
      half = {height * meters * 0.5_f32 - r, 0_f32}.max
      lift = r + half + MARGIN
      center = Vector.new(feet.x * meters, feet.y * meters + lift, feet.z * meters)
      climb = step * meters
      settings = CharacterSettings.new(margin: MARGIN, snap: climb, autostep_max_height: climb,
        autostep_min_width: {r * 0.5_f32, MARGIN}.max)
      moved = physics.move_shape(center, half, r, delta * meters, settings, exclude: exclude)
      after = center + moved.translation
      {Garnet::Math::Vec3.new(after.x, after.y - lift, after.z) * @plugin.units_per_meter, moved.grounded?}
    end

    def footprints(world : Garnet::World) : Array(Garnet::Scene::Footprint3D)
      found = [] of Garnet::Scene::Footprint3D
      @plugin.each_collider do |_, collider, matrix|
        found << Obstacles.footprint(collider, matrix) unless collider.sensor?
      end
      found
    end

    def signature(world : Garnet::World) : UInt64
      @plugin.collider_revision
    end

    private def target(ignore : Garnet::Entity?) : Tuple(World, Body?)
      physics = ignore ? @plugin.physics(ignore) : @plugin.physics
      body = ignore.try { |entity| @plugin.body?(entity) }
      {physics, body && physics.includes?(body) ? body : nil}
    end

    # The XZ footprint of *collider* on an entity whose world matrix is
    # *matrix*: a circle for round shapes, otherwise a box around the shape
    # turned by the entity's yaw.
    def self.footprint(collider : Collider, matrix : Garnet::Math::Mat4) : Garnet::Scene::Footprint3D
      _, _, scale = Plugin.decompose(matrix)
      sx, sz = scale.x.abs, scale.z.abs
      offset = collider.offset
      low, high = local_bounds(collider)
      center = Vector.new(offset.x + (low.x + high.x) * 0.5_f32, offset.y, offset.z + (low.z + high.z) * 0.5_f32)
      world = matrix * Garnet::Math::Mat4.identity.translate(center)
      x, z = world.translation.x, world.translation.z
      if collider.shape.round?
        Garnet::Scene::Footprint3D.circle(x, z, collider.radius * {sx, sz}.max)
      else
        yaw = ::Math.atan2(matrix[0, 2].to_f64, matrix[2, 2].to_f64).to_f32
        Garnet::Scene::Footprint3D.new(x, z, (high.x - low.x) * 0.5_f32 * sx, (high.z - low.z) * 0.5_f32 * sz, yaw)
      end
    end

    private def self.local_bounds(collider : Collider) : Tuple(Vector, Vector)
      case collider.shape
      when .box?
        half = collider.half_extents
        {Vector.new(-half.x, -half.y, -half.z), half}
      when .convex_hull?, .triangle_mesh?
        points = collider.points
        return {Vector.new, Vector.new} if points.empty?
        low = points.reduce { |acc, point| Vector.new({acc.x, point.x}.min, {acc.y, point.y}.min, {acc.z, point.z}.min) }
        high = points.reduce { |acc, point| Vector.new({acc.x, point.x}.max, {acc.y, point.y}.max, {acc.z, point.z}.max) }
        {low, high}
      else
        {Vector.new, Vector.new}
      end
    end
  end
end
