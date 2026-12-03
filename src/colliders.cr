module Garnet::Physics3D::Scene
  class Plugin
    # The body a `Collider` entity owns, and what it was built from.
    private class ColliderState
      property body : Body
      property physics : World
      property collider : Collider
      property rigid : RigidBody?
      # The world matrix the body last matched, in scene units.
      property matrix : Garnet::Math::Mat4
      property scale : Vector
      # Whether the body hasn't been stepped yet.
      property? fresh = true

      def initialize(@body, @physics, @collider, @rigid, @matrix, @scale)
      end

      def kind : BodyKind
        @rigid.try(&.kind) || BodyKind::Static
      end
    end

    @colliders = Hash(Garnet::Entity, ColliderState).new.compare_by_identity
    @transforms = Garnet::Scene.new

    # The `Collider` entities with a body, and their world matrices, for
    # footprints. Yields the collider and the world matrix it matched.
    def each_collider(& : Garnet::Entity, Collider, Garnet::Math::Mat4 ->) : Nil
      @colliders.each do |entity, state|
        yield entity, state.collider, state.matrix unless entity.dead?
      end
    end

    # Changes whenever a collider is created, removed, reshaped or moved.
    def collider_revision : UInt64
      @collider_revision
    end

    @collider_revision = 0_u64

    private def install_colliders(world : Garnet::World) : Nil
      world.on_add(Collider) { |entity, _| create_collider(entity) }
      world.on_remove(Collider) { |entity, _| remove_collider(entity) }
      world.query(Collider) { |entity, _| create_collider(entity) }
      world.schedule.add(:update, -1000, name: "physics3d.colliders") { |current, _| sync_colliders(current) }
    end

    # Creates *entity*'s body from its `Collider` at its world transform.
    private def create_collider(entity : Garnet::Entity) : Nil
      return if entity.dead? || entity.world.nil?
      collider = entity[Collider]? || return
      if entity[BodyDescription]? || entity[BodyBinding]?
        raise Error.new("Choose a Collider or a BodyDescription/BodyBinding, not both")
      end
      remove_collider(entity)
      matrix = @transforms.world_transform_3d(entity)
      position, orientation, scale = Plugin.decompose(matrix)
      rigid = entity[RigidBody]?
      kind = rigid.try(&.kind) || BodyKind::Static
      simulation = physics(entity)
      meters = 1_f32 / @units_per_meter
      body = simulation.compound(kind, [collider.part(scale, @units_per_meter)], at: position * meters,
        category: collider.category, mask: collider.mask, sensor: collider.sensor?)
      simulation.teleport(body, position * meters, orientation)
      simulation.material(body, friction: collider.friction, restitution: collider.restitution, density: collider.density)
      if rigid && kind.dynamic?
        simulation.damping(body, linear: rigid.linear_damping, angular: rigid.angular_damping)
        simulation.gravity_scale(body, rigid.gravity_scale)
        simulation.ccd(body) if rigid.ccd?
      end
      @colliders[entity] = ColliderState.new(body, simulation, collider, rigid, matrix, scale)
      @entities[body] = entity
      @bodies[entity] = body
      @body_worlds[body] = simulation
      @collider_revision &+= 1
    end

    private def remove_collider(entity : Garnet::Entity) : Nil
      state = @colliders.delete(entity) || return
      body = state.body
      if @entities[body]?.same?(entity)
        @entities.delete(body)
        @retired[body] = entity
      end
      @bodies.delete(entity) if @bodies[entity]? == body
      @body_worlds.delete(body)
      state.physics.remove(body) if !state.physics.closed? && state.physics.includes?(body)
      @collider_revision &+= 1
    end

    # Recreates bodies whose `Collider` or `RigidBody` changed, and moves
    # static and kinematic bodies to their entities' transforms.
    private def sync_colliders(world : Garnet::World) : Nil
      rebuild = [] of Garnet::Entity
      @colliders.each do |entity, state|
        next if entity.dead?
        if entity[Collider]? != state.collider || entity[RigidBody]? != state.rigid
          rebuild << entity
          next
        end
        next if state.kind.dynamic? && !state.fresh?
        matrix = @transforms.world_transform_3d(entity)
        next if matrix == state.matrix
        position, orientation, scale = Plugin.decompose(matrix)
        unless Plugin.close?(scale, state.scale)
          rebuild << entity
          next
        end
        meters = 1_f32 / @units_per_meter
        next unless state.physics.includes?(state.body)
        if state.kind.kinematic? && !state.fresh?
          state.physics.kinematic_target(state.body, position * meters, orientation)
        else
          state.physics.teleport(state.body, position * meters, orientation)
        end
        state.matrix = matrix
        @collider_revision &+= 1
      end
      rebuild.each { |entity| create_collider(entity) }
    end

    # Writes dynamic collider bodies' poses to their entities' `Pose3D`,
    # so their world transforms match the bodies.
    private def write_collider_poses : Nil
      @colliders.each do |entity, state|
        next if entity.dead? || !state.physics.includes?(state.body)
        state.fresh = false
        next unless state.kind.dynamic?
        pose = state.physics.pose(state.body)
        target = Garnet::Math::Transform3D.new(pose.position * @units_per_meter, pose.orientation, state.scale).matrix
        write_collider_pose(entity, target)
        state.matrix = target
        @collider_revision &+= 1
      end
    end

    # Sets *entity*'s `Pose3D` so its world matrix becomes *target*.
    private def write_collider_pose(entity : Garnet::Entity, target : Garnet::Math::Mat4) : Nil
      parent = entity.parent.try { |node| @transforms.world_transform_3d(node).inverse_affine_3d? } || Garnet::Math::Mat4.identity
      local = entity[Garnet::Scene::Components::Transform3D]?.try(&.matrix.inverse_affine_3d?) || Garnet::Math::Mat4.identity
      entity << Garnet::Scene::Components::Pose3D.new(parent * target * local)
    end

    # Applies a `Teleport` (parent-local scene units) or `SetVelocity` to a
    # dynamic collider body.
    private def collider_commands(world : Garnet::World, entity : Garnet::Entity, state : ColliderState) : Nil
      meters = 1_f32 / @units_per_meter
      if teleport = entity[Teleport]?
        if state.kind.dynamic?
          parent = entity.parent.try { |node| @transforms.world_transform_3d(node) } || Garnet::Math::Mat4.identity
          position = parent * Garnet::Math::Mat4.identity.translate(teleport.position)
          target = Garnet::Math::Transform3D.new(position.translation, state.physics.pose(state.body).orientation, state.scale).matrix
          state.physics.teleport(state.body, target.translation * meters)
          write_collider_pose(entity, target)
          state.matrix = target
        end
        world.remove(entity, Teleport)
      end
      if velocity = entity[SetVelocity]?
        state.physics.velocity(state.body, velocity.linear * meters) if state.kind.dynamic?
        world.remove(entity, SetVelocity)
      end
    end

    private def close_colliders : Nil
      @colliders.each_value do |state|
        state.physics.remove(state.body) if !state.physics.closed? && state.physics.includes?(state.body)
      end
      @colliders.clear
    end

    # Splits a world matrix into translation, rotation and per-axis scale.
    def self.decompose(matrix : Garnet::Math::Mat4) : Tuple(Vector, Garnet::Math::Quaternion, Vector)
      axes = {0, 1, 2}.map do |column|
        x, y, z = matrix[0, column], matrix[1, column], matrix[2, column]
        ::Math.sqrt(x * x + y * y + z * z).to_f32
      end
      determinant = matrix[0, 0] * (matrix[1, 1] * matrix[2, 2] - matrix[2, 1] * matrix[1, 2]) -
                    matrix[0, 1] * (matrix[1, 0] * matrix[2, 2] - matrix[2, 0] * matrix[1, 2]) +
                    matrix[0, 2] * (matrix[1, 0] * matrix[2, 1] - matrix[2, 0] * matrix[1, 1])
      scale = Vector.new(determinant < 0 ? -axes[0] : axes[0], axes[1], axes[2])
      {matrix.translation, Garnet::Math::Quaternion.from_matrix(matrix), scale}
    end

    # Whether two scales match to within a small relative tolerance.
    def self.close?(first : Vector, second : Vector) : Bool
      size = {first.x.abs, first.y.abs, first.z.abs, 1_f32}.max
      {first.x - second.x, first.y - second.y, first.z - second.z}.all? { |delta| delta.abs <= 1e-4_f32 * size }
    end
  end
end
