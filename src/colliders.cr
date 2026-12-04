require "log"

module Garnet::Physics3D::Scene
  class Plugin
    Log = ::Log.for("garnet.physics3d.scene")

    # One `Collider` entity's share of a body.
    private class PartState
      getter entity : Garnet::Entity
      # The authored collider, compared each step to spot edits.
      getter collider : Collider
      # The collider as built: a mesh hull's points filled in.
      getter resolved : Collider
      # The part's world matrix relative to the owner's when built.
      getter local : Garnet::Math::Mat4
      # The number its collider reports in contacts (0 for the first).
      getter number : UInt32

      def initialize(@entity, @collider, @resolved, @local, @number)
      end
    end

    # The body a group of `Collider` entities make, and what it was built
    # from. The owner is the entity with the `RigidBody` (or, without one,
    # the lone static collider).
    private class ColliderState
      property body : Body
      property physics : World
      getter owner : Garnet::Entity
      getter parts : Array(PartState)
      property rigid : RigidBody?
      # The owner's world matrix the body last matched, in scene units.
      property matrix : Garnet::Math::Mat4
      property scale : Vector
      # Whether the body hasn't been stepped yet.
      property? fresh = true

      def initialize(@body, @physics, @owner, @parts, @rigid, @matrix, @scale)
      end

      def kind : BodyKind
        @rigid.try(&.kind) || BodyKind::Static
      end

      # Whether only the owner's own collider makes the body.
      def single? : Bool
        @parts.size == 1 && @parts.first.entity.same?(@owner)
      end
    end

    # Bodies by owner entity.
    @colliders = Hash(Garnet::Entity, ColliderState).new.compare_by_identity
    # Owners by part entity.
    @part_owners = Hash(Garnet::Entity, Garnet::Entity).new.compare_by_identity
    # Part entities by body and part number.
    @part_entities = {} of Tuple(Body, UInt32) => Garnet::Entity
    @retired_parts = {} of Tuple(Body, UInt32) => Garnet::Entity
    @transforms = Garnet::Scene.new
    @structure_revision = 0_u64
    @regroup = false

    # The `Collider` entities with a body, and their world matrices, for
    # footprints. Yields each collider entity, its collider (a mesh hull's
    # points filled in) and its world matrix.
    def each_collider(& : Garnet::Entity, Collider, Garnet::Math::Mat4 ->) : Nil
      @colliders.each do |owner, state|
        next if owner.dead?
        state.parts.each do |part|
          next if part.entity.dead?
          yield part.entity, part.resolved, state.matrix * part.local
        end
      end
    end

    # The entity whose collider is part *number* of *body*: the owner's own
    # collider or one of the `Collider` entities beneath a `RigidBody`.
    # Contacts name parts in `Contact#first_part` and `#second_part`.
    def entity?(body : Body, number : UInt32) : Garnet::Entity?
      @part_entities[{body, number}]? || (number == 0 ? @tracked[body]? || @entities[body]? : nil)
    end

    # Changes whenever a collider is created, removed, reshaped or moved.
    def collider_revision : UInt64
      @collider_revision
    end

    @collider_revision = 0_u64

    private def install_colliders(world : Garnet::World) : Nil
      world.on_add(Collider) { |entity, _| refresh_group(entity) }
      world.on_remove(Collider) { |entity, _| release_part(entity) }
      world.on_add(RigidBody) { |_, _| @regroup = true }
      world.on_remove(RigidBody) { |_, _| @regroup = true }
      regroup(world)
      world.schedule.add(:update, -1000, name: "physics3d.colliders") { |current, _| sync_colliders(current) }
    end

    # The entity whose body a collider on *entity* joins: the nearest
    # entity with a `RigidBody`, itself included, or *entity* itself.
    def collider_owner(entity : Garnet::Entity) : Garnet::Entity
      node = entity
      while node
        return node if node[RigidBody]?
        node = node.parent
      end
      entity
    end

    # The live `Collider` entities that make *owner*'s body: its own, then
    # those beneath it (not under another `RigidBody`) in id order.
    private def group_of(owner : Garnet::Entity) : Array(Garnet::Entity)
      return [] of Garnet::Entity if owner.dead?
      found = [] of Garnet::Entity
      found << owner if owner[Collider]?
      if owner[RigidBody]?
        beneath = [] of Garnet::Entity
        collect_parts(owner, beneath)
        found.concat(beneath.sort_by!(&.id))
      end
      found
    end

    private def collect_parts(node : Garnet::Entity, found : Array(Garnet::Entity)) : Nil
      node.children.each do |child|
        next if child.dead? || child[RigidBody]?
        found << child if child[Collider]?
        collect_parts(child, found)
      end
    end

    # Rebuilds the body *entity*'s collider belongs to, and the one it
    # belonged to before.
    private def refresh_group(entity : Garnet::Entity) : Nil
      return if entity.dead? || entity.world.nil?
      owner = collider_owner(entity)
      previous = @part_owners[entity]?
      build_group(owner)
      build_group(previous) if previous && !previous.same?(owner)
    end

    # Removes the body *entity*'s collider was part of at once; a body
    # with other parts is rebuilt without it by the next sync, so a whole
    # subtree being destroyed isn't rebuilt once per collider.
    private def release_part(entity : Garnet::Entity) : Nil
      owner = @part_owners[entity]? || return
      remove_collider(owner)
      @rebuild << owner if !owner.same?(entity) || entity[RigidBody]?
    end

    @rebuild = [] of Garnet::Entity

    # Matches every body to the current hierarchy: rebuilds those whose
    # colliders changed hands and removes those left without colliders.
    private def regroup(world : Garnet::World) : Nil
      @regroup = false
      @structure_revision = world.structure_revision
      groups = Hash(Garnet::Entity, Array(Garnet::Entity)).new.compare_by_identity
      world.query(Collider) do |entity, _|
        next if entity.dead?
        owner = collider_owner(entity)
        groups[owner] ||= group_of(owner)
      end
      @colliders.keys.each { |owner| remove_collider(owner) unless groups.has_key?(owner) }
      groups.each do |owner, parts|
        current = @colliders[owner]?
        next if current && current.parts.map(&.entity) == parts
        build_group(owner, parts)
      end
    end

    # Creates *owner*'s body from its group's colliders at their world
    # transforms, replacing any it had.
    private def build_group(owner : Garnet::Entity, parts : Array(Garnet::Entity) = group_of(owner)) : Nil
      remove_collider(owner)
      return if parts.empty? || owner.world.nil?
      claim(owner, parts)
      matrix = @transforms.world_transform_3d(owner)
      position, orientation, scale = Plugin.decompose(matrix)
      built = posed_parts(owner, parts, matrix, position, orientation)
      return if built.empty?
      rigid = owner[RigidBody]?
      simulation = physics(owner)
      body = create_body(simulation, rigid, built, position, orientation)
      states = built.map(&.first)
      @colliders[owner] = ColliderState.new(body, simulation, owner, states, rigid, matrix, scale)
      @entities[body] = owner
      @body_worlds[body] = simulation
      states.each do |state|
        @part_owners[state.entity] = owner
        @bodies[state.entity] = body
        @part_entities[{body, state.number}] = state.entity
      end
      @bodies[owner] = body
      @collider_revision &+= 1
    end

    # Takes *parts* from the bodies that had them; those are rebuilt
    # without them by the next sync.
    private def claim(owner : Garnet::Entity, parts : Array(Garnet::Entity)) : Nil
      parts.each do |part|
        if part[BodyDescription]? || part[BodyBinding]?
          raise Error.new("Choose a Collider or a BodyDescription/BodyBinding, not both")
        end
        other = @part_owners[part]?
        next if other.nil? || other.same?(owner)
        remove_collider(other)
        @rebuild << other
      end
    end

    # The parts' states and physics parts in the body space of *owner*,
    # whose world matrix is *matrix*, skipping meshes that can't load.
    private def posed_parts(owner : Garnet::Entity, parts : Array(Garnet::Entity), matrix : Garnet::Math::Mat4,
                            position : Vector, orientation : Garnet::Math::Quaternion) : Array(Tuple(PartState, ColliderPart))
      inverse = matrix.inverse_affine_3d? || Garnet::Math::Mat4.identity
      built = [] of Tuple(PartState, ColliderPart)
      parts.each do |entity|
        collider = entity[Collider]? || next
        resolved = resolve(collider, owner) || next
        world_matrix = entity.same?(owner) ? matrix : @transforms.world_transform_3d(entity)
        part = posed_part(resolved, world_matrix, position, orientation)
        built << {PartState.new(entity, collider, resolved, inverse * world_matrix, built.size.to_u32), part}
      end
      built
    end

    # Creates the body: the first part makes it, the rest are attached.
    private def create_body(simulation : World, rigid : RigidBody?, built : Array(Tuple(PartState, ColliderPart)),
                            position : Vector, orientation : Garnet::Math::Quaternion) : Body
      kind = rigid.try(&.kind) || BodyKind::Static
      meters = 1_f32 / @units_per_meter
      first, first_part = built.first
      collider = first.resolved
      body = simulation.compound(kind, [first_part], at: position * meters, category: collider.category,
        mask: collider.mask, sensor: collider.sensor?)
      simulation.material(body, friction: collider.friction, restitution: collider.restitution, density: collider.density)
      built.skip(1).each do |state, part|
        added = state.resolved
        simulation.attach(body, state.number, part, category: added.category, mask: added.mask,
          sensor: added.sensor?, friction: added.friction, restitution: added.restitution, density: added.density)
      end
      simulation.teleport(body, position * meters, orientation)
      if rigid && kind.dynamic?
        simulation.damping(body, linear: rigid.linear_damping, angular: rigid.angular_damping)
        simulation.gravity_scale(body, rigid.gravity_scale)
        simulation.ccd(body) if rigid.ccd?
      end
      body
    end

    # *collider*'s physics part in body space, for a collider entity whose
    # world matrix is *matrix* on a body at *position* and *orientation*.
    private def posed_part(collider : Collider, matrix : Garnet::Math::Mat4, position : Vector,
                           orientation : Garnet::Math::Quaternion) : ColliderPart
      place, turn, scale = Plugin.decompose(matrix)
      part = collider.part(scale, @units_per_meter)
      inverse = orientation.conjugate
      relative = inverse * turn
      offset = inverse.rotate((place - position) * (1_f32 / @units_per_meter)) + relative.rotate(part.offset)
      part.copy_with(offset: offset, orientation: relative)
    end

    # *collider* with a mesh hull's points filled in, or `nil` (and a
    # warning) when its mesh can't be loaded.
    private def resolve(collider : Collider, owner : Garnet::Entity) : Collider?
      return collider if !collider.shape.convex_hull? || !collider.points.empty? || collider.mesh.empty?
      hulls = owner.world.try(&.resource?(MeshHulls))
      points = hulls.try(&.points?(collider.mesh))
      unless points
        if @missing_meshes.add?(collider.mesh)
          Log.warn { hulls ? "Collider mesh #{collider.mesh} has no hull; skipping it" : "No MeshHulls resource to load collider mesh #{collider.mesh}" }
        end
        return
      end
      collider.with_points(points)
    end

    @missing_meshes = Set(String).new

    private def remove_collider(owner : Garnet::Entity) : Nil
      state = @colliders.delete(owner) || return
      body = state.body
      if @entities[body]?.same?(owner)
        @entities.delete(body)
        @retired[body] = owner
      end
      state.parts.each do |part|
        @part_owners.delete(part.entity) if @part_owners[part.entity]?.same?(owner)
        @bodies.delete(part.entity) if @bodies[part.entity]? == body
        if entity = @part_entities.delete({body, part.number})
          @retired_parts[{body, part.number}] = entity
        end
      end
      @bodies.delete(owner) if @bodies[owner]? == body
      @body_worlds.delete(body)
      state.physics.remove(body) if !state.physics.closed? && state.physics.includes?(body)
      @collider_revision &+= 1
    end

    # Recreates bodies whose colliders, `RigidBody` or part layout changed,
    # and moves static and kinematic bodies to their entities' transforms.
    private def sync_colliders(world : Garnet::World) : Nil
      pending, @rebuild = @rebuild, [] of Garnet::Entity
      pending.each { |owner| build_group(owner) unless owner.dead? || @colliders.has_key?(owner) }
      regroup(world) if @regroup || world.structure_revision != @structure_revision
      rebuild = [] of Garnet::Entity
      @colliders.each do |owner, state|
        rebuild << owner unless owner.dead? || follow(owner, state)
      end
      rebuild.each { |owner| build_group(owner) }
    end

    # Moves a static or kinematic body to its owner's transform. Returns
    # false when the body has to be rebuilt instead.
    private def follow(owner : Garnet::Entity, state : ColliderState) : Bool
      return false if edited?(owner, state)
      moving = !state.kind.dynamic? || state.fresh?
      matrix = moving ? @transforms.world_transform_3d(owner) : state.matrix
      return false unless state.single? || parts_in_place?(state, @transforms.world_transform_3d(owner))
      return true if !moving || matrix == state.matrix
      position, orientation, scale = Plugin.decompose(matrix)
      return false unless Plugin.close?(scale, state.scale)
      return true unless state.physics.includes?(state.body)
      meters = 1_f32 / @units_per_meter
      if state.kind.kinematic? && !state.fresh?
        state.physics.kinematic_target(state.body, position * meters, orientation)
      else
        state.physics.teleport(state.body, position * meters, orientation)
      end
      state.matrix = matrix
      @collider_revision &+= 1
      true
    end

    # Whether a part's `Collider` or the owner's `RigidBody` changed.
    private def edited?(owner : Garnet::Entity, state : ColliderState) : Bool
      owner[RigidBody]? != state.rigid ||
        state.parts.any? { |part| !part.entity.dead? && part.entity[Collider]? != part.collider }
    end

    # Whether every part still sits where it was relative to the owner,
    # whose world matrix is *matrix*.
    private def parts_in_place?(state : ColliderState, matrix : Garnet::Math::Mat4) : Bool
      inverse = matrix.inverse_affine_3d? || Garnet::Math::Mat4.identity
      state.parts.all? do |part|
        part.entity.dead? || Plugin.close?(inverse * @transforms.world_transform_3d(part.entity), part.local)
      end
    end

    # Writes dynamic collider bodies' poses to their owners' `Pose3D`,
    # so their world transforms match the bodies.
    private def write_collider_poses : Nil
      @colliders.each do |owner, state|
        next if owner.dead? || !state.physics.includes?(state.body)
        state.fresh = false
        next unless state.kind.dynamic?
        pose = state.physics.pose(state.body)
        target = Garnet::Math::Transform3D.new(pose.position * @units_per_meter, pose.orientation, state.scale).matrix
        write_collider_pose(owner, target)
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
      @part_owners.clear
      @part_entities.clear
      @retired_parts.clear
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

    # Whether two matrices match to within a small tolerance.
    def self.close?(first : Garnet::Math::Mat4, second : Garnet::Math::Mat4) : Bool
      4.times.all? do |row|
        4.times.all? do |column|
          a, b = first[row, column], second[row, column]
          (a - b).abs <= 1e-4_f32 * {a.abs, b.abs, 1_f32}.max
        end
      end
    end
  end
end
