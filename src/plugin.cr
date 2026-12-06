module Garnet::Physics3D::Scene
  # Defines a world event for one contact or trigger transition.
  macro define_transition_event(name, doc, first, second)
    # {{doc.id}}
    #
    # An endpoint is `nil` when its body is not bound to an entity, such as a
    # tile collider. An end event can name an entity destroyed during the
    # previous step.
    struct {{name.id}}
      # The entity bound to `contact.first`.
      getter {{first.id}} : Garnet::Entity?
      # The entity bound to `contact.second`.
      getter {{second.id}} : Garnet::Entity?
      # The raw body transition.
      getter contact : Contact

      def initialize(@{{first.id}} : Garnet::Entity?, @{{second.id}} : Garnet::Entity?, @contact : Contact)
      end

      {% if first.id != "first".id %}
        # Alias of `#{{first.id}}`.
        def first : Garnet::Entity?
          @{{first.id}}
        end

        # Alias of `#{{second.id}}`.
        def second : Garnet::Entity?
          @{{second.id}}
        end
      {% end %}

      # Reports whether *entity* is one of the endpoints.
      def involves?(entity : Garnet::Entity) : Bool
        @{{first.id}}.same?(entity) || @{{second.id}}.same?(entity)
      end

      # Returns the endpoint opposite *entity*, or `nil`.
      def other(entity : Garnet::Entity) : Garnet::Entity?
        if @{{first.id}}.same?(entity)
          @{{second.id}}
        elsif @{{second.id}}.same?(entity)
          @{{first.id}}
        end
      end
    end
  end

  define_transition_event ContactBegan, "Emitted when two bodies start touching.", first, second
  define_transition_event ContactEnded, "Emitted when two bodies stop touching.", first, second
  define_transition_event TriggerEntered, "Emitted when a body starts overlapping a sensor. The endpoints are the collider entities involved: for a body made of several `Collider`s, the part's own entity.", sensor, visitor
  define_transition_event TriggerExited, "Emitted when a body stops overlapping a sensor, naming the same entities as `TriggerEntered`.", sensor, visitor
  define_transition_event ImpactOccurred, "Emitted when a contact exceeds a body's configured impact threshold (`Physics3D::World#impact_threshold`).", first, second

  # Emitted when a breakable joint snaps during a physics step (`Physics3D::World#broken_joints`).
  struct JointBroken
    getter joint : Joint

    def initialize(@joint : Joint)
    end
  end

  # Simulates 3D physics for a `Garnet::World`.
  #
  # ```
  # world.add_plugin(Garnet::Physics3D::Scene::Plugin.new)
  # ball = world.spawn(Garnet::Physics3D::Scene::BodyDescription.new(:dynamic, V.new(0, 3, 0),
  #   [Garnet::Physics3D::ColliderPart.new(:sphere, V.new(0.5, 0, 0))]), model)
  # world.schedule.add(:update, name: "game.hits") do |w, _|
  #   w.events(Garnet::Physics3D::Scene::ContactBegan) { |hit| ... }
  # end
  # ```
  #
  # - Adding a `BodyDescription` creates a body and a `BodyBinding`; removing
  #   the description or destroying the entity removes the body.
  # - A `BodyBinding` added by the game borrows an existing body.
  # - The `"physics3d.step"` system runs in `FixedUpdate`: it applies
  #   `KinematicTarget`s, steps once, writes each bound entity's
  #   `Scene::Components::Pose3D` (parent-local, in scene units) and emits
  #   `ContactBegan`, `ContactEnded`, `TriggerEntered` and `TriggerExited`.
  # - The `Physics3D::World` is available as a world resource for queries.
  # - A `Space` on an entity gives its subtree a separate world; see
  #   `#physics(entity)`.
  #
  # Keep physics entities under a stationary parent (or at the root): poses
  # are written in parent space.
  class Plugin
    include Garnet::Plugin

    # Whether `#step` advances the worlds (see `#initialize`).
    getter? simulate : Bool

    # Conversion from meters to scene units.
    getter units_per_meter : Float32
    @physics : World?
    @owns_physics : Bool
    @gravity : Vector
    @order : Int32
    @simulate : Bool
    @entities = {} of Body => Garnet::Entity
    @bodies = Hash(Garnet::Entity, Body).new.compare_by_identity
    @owned = {} of Body => BodyDescription
    @retired = {} of Body => Garnet::Entity
    @spaces = Hash(Garnet::Entity, World).new.compare_by_identity
    @tracked = {} of Body => Garnet::Entity
    @body_worlds = {} of Body => World
    @obstacles : Obstacles?
    @mesh_hulls : MeshHulls?

    # Uses *physics* when given (borrowed; the caller closes it), otherwise
    # creates a world with the schedule's fixed step and *gravity*, closed with
    # the plugin. *order* positions the step among other fixed-update systems.
    #
    # With *simulate* false the plugin keeps bodies in step with their
    # entities but never advances the worlds or writes poses, for previews of
    # authored scenes that queries and footprints still see.
    #
    # *mesh_points* loads a mesh asset's vertex positions for
    # `Collider#mesh` hulls: the plugin installs a `MeshHulls` over it unless
    # the world already has one.
    def initialize(physics : World? = nil, *, units_per_meter : Number = 1_f32, @gravity : Vector = World::DEFAULT_GRAVITY,
                   @order : Int32 = 0, @simulate : Bool = true, @mesh_points : MeshHulls::Source? = nil)
      @physics = physics
      @owns_physics = physics.nil?
      @units_per_meter = units_per_meter.to_f32
      unless @units_per_meter.finite? && @units_per_meter > 0
        raise ArgumentError.new("Scene units per meter must be positive and finite")
      end
    end

    # The `Garnet::Scene::Obstacles3D` the plugin installs, so
    # `Scene::CollisionWorld3D` movement queries use the physics colliders.
    def obstacles : Obstacles
      @obstacles ||= Obstacles.new(self)
    end

    # The simulated world. Raises `Error` before the plugin is built.
    def physics : World
      @physics || raise Error.new("Physics plugin is not installed")
    end

    # The world simulating *entity*: the world of its nearest `Space`
    # (itself or an ancestor), created on first use, otherwise `#physics`.
    # Use it for raycasts and character movement inside a space.
    def physics(entity : Garnet::Entity) : World
      root = space_root?(entity)
      root ? space_world(root) : physics
    end

    # The root of the `Space` containing *entity*, or `nil` when it uses the
    # default world.
    def space_root?(entity : Garnet::Entity) : Garnet::Entity?
      node = entity
      while node
        return node if node[Space]?
        node = node.parent
      end
    end

    # The worlds of the spaces created so far, by root entity.
    def spaces : Hash(Garnet::Entity, World)
      @spaces.dup
    end

    # Returns the body bound to *entity*, or `nil`.
    def body?(entity : Garnet::Entity) : Body?
      @bodies[entity]?
    end

    # Returns the entity bound to *body*, or `nil`.
    def entity?(body : Body) : Garnet::Entity?
      @entities[body]? || @tracked[body]?
    end

    # Reports *body*, created by other code in one of the plugin's worlds,
    # as *entity* in contact and trigger events, without binding it: the
    # plugin neither moves it nor removes it. Use it for helper bodies such
    # as trigger volumes. `#untrack` stops.
    def track(body : Body, entity : Garnet::Entity) : Nil
      @tracked[body] = entity
    end

    # Stops reporting *body* (see `#track`). Transitions ending in the next
    # step still name its entity.
    def untrack(body : Body) : Nil
      if entity = @tracked.delete(body)
        @retired[body] = entity
      end
    end

    # Reports whether the plugin created *body* from a `BodyDescription`.
    def owns?(body : Body) : Bool
      @owned.has_key?(body)
    end

    def build(world : Garnet::World) : Nil
      physics = @physics ||= World.new(world.schedule.fixed_seconds, @gravity)
      unless world.schedule.fixed_seconds == physics.timestep
        raise Error.new("Schedule and physics timesteps must match")
      end
      world.add_resource(physics)
      world.add_resource(obstacles.as(Garnet::Scene::Obstacles3D))
      if (source = @mesh_points) && !world.resource?(MeshHulls)
        @mesh_hulls = world.add_resource(MeshHulls.new(source))
      end
      world.on_add(BodyDescription) { |entity, description| create(entity, description) }
      world.on_remove(BodyDescription) { |entity, _| release_description(world, entity) }
      world.on_add(BodyBinding) { |entity, binding| attach(entity, binding.body) }
      world.on_remove(BodyBinding) { |entity, binding| detach(entity, binding.body) }
      world.query(BodyBinding, without: {BodyDescription}) { |entity, binding| attach(entity, binding.body) }
      world.query(BodyDescription) { |entity, description| create(entity, description) }
      world.on_remove(Space) { |root, _| close_space(root) }
      world.on_add(Teleport) { |entity, _| apply_commands(world, entity) }
      world.on_add(SetVelocity) { |entity, _| apply_commands(world, entity) }
      world.schedule.add(:fixed_update, @order, name: "physics3d.step") { |w, _| step(w) }
      install_colliders(world)
    end

    # Runs one fixed step: reconcile changed components, apply kinematic
    # targets, simulate, write poses and emit transition events.
    def step(world : Garnet::World) : Nil
      physics = self.physics
      world.query(BodyDescription, BodyBinding, changed: {BodyDescription}) do |entity, description, binding|
        replace(entity, binding.body, description) if @owned[binding.body]? != description
      end
      world.query(BodyBinding, changed: {BodyBinding}) do |entity, binding|
        previous = @bodies[entity]?
        if previous != binding.body
          detach(entity, previous) if previous
          attach(entity, binding.body)
        end
      end
      sync_colliders(world)
      return unless @simulate
      world.query(BodyBinding, has: {Teleport}) { |entity, _| apply_commands(world, entity) }
      world.query(BodyBinding, has: {SetVelocity}, without: {Teleport}) { |entity, _| apply_commands(world, entity) }
      world.query(Collider, has: {Teleport}) { |entity, _| apply_commands(world, entity) }
      world.query(Collider, has: {SetVelocity}, without: {Teleport}) { |entity, _| apply_commands(world, entity) }
      scale = 1_f32 / @units_per_meter
      world.query(BodyBinding, KinematicTarget) do |_, binding, target|
        if (owner = @body_worlds[binding.body]?) && owner.includes?(binding.body)
          if orientation = target.orientation
            owner.kinematic_target(binding.body, target.position * scale, orientation)
          else
            owner.kinematic_target(binding.body, target.position * scale)
          end
        end
      end
      stepped = [physics]
      @spaces.each { |root, space| stepped << space if !root.dead? && root[Space]?.try(&.active?) }
      stepped.each(&.advance)
      world.query(BodyBinding, Garnet::Mut(Garnet::Scene::Components::Pose3D)) do |_, binding, pose|
        owner = @body_worlds[binding.body]?
        next unless owner && owner.includes?(binding.body)
        pose.value = Scene.local_pose(owner.pose(binding.body), @units_per_meter)
      end
      write_collider_poses
      stepped.each { |simulated| emit_transitions(world, simulated) }
      @retired.clear
      @retired_parts.clear
    end

    private def emit_transitions(world : Garnet::World, physics : World) : Nil
      physics.each_contact do |contact|
        first, second = endpoint(contact.first), endpoint(contact.second)
        next unless first || second
        if contact.began?
          world.emit(ContactBegan.new(first, second, contact))
        else
          world.emit(ContactEnded.new(first, second, contact))
        end
      end
      physics.each_trigger do |contact|
        sensor = endpoint(contact.first, contact.first_part)
        visitor = endpoint(contact.second, contact.second_part)
        next unless sensor || visitor
        if contact.began?
          world.emit(TriggerEntered.new(sensor, visitor, contact))
        else
          world.emit(TriggerExited.new(sensor, visitor, contact))
        end
      end
      physics.impacts.each do |impact|
        first, second = endpoint(impact.first), endpoint(impact.second)
        next unless first || second
        world.emit(ImpactOccurred.new(first, second, impact))
      end
      physics.broken_joints.each do |joint|
        world.emit(JointBroken.new(joint))
      end
    end

    def close(world : Garnet::World) : Nil
      close_colliders
      world.remove_resource(Garnet::Scene::Obstacles3D) if world.resource?(Garnet::Scene::Obstacles3D).same?(@obstacles)
      if hulls = @mesh_hulls
        world.remove_resource(MeshHulls) if world.resource?(MeshHulls).same?(hulls)
        @mesh_hulls = nil
      end
      @spaces.each_value { |space| space.close unless space.closed? }
      @spaces.clear
      @body_worlds.clear
      if (physics = @physics) && !physics.closed?
        @owned.each_key { |body| physics.remove(body) if physics.includes?(body) }
        physics.close if @owns_physics
      end
      world.remove_resource(World) if world.resource?(World).same?(@physics)
      @owned.clear
      @entities.clear
      @bodies.clear
      @tracked.clear
      @retired.clear
      @physics = nil if @owns_physics
    end

    # Applies and removes the entity's `Teleport` and `SetVelocity` once it
    # has a body.
    private def apply_commands(world : Garnet::World, entity : Garnet::Entity) : Nil
      return if entity.dead?
      if state = @colliders[entity]?
        return collider_commands(world, entity, state)
      end
      return unless (body = @bodies[entity]?) && (physics = @body_worlds[body]?) && physics.includes?(body)
      scale = 1_f32 / @units_per_meter
      if teleport = entity[Teleport]?
        body = teleport(physics, entity, body, teleport.position * scale)
        entity << Scene.local_pose(physics.pose(body), @units_per_meter)
        world.remove(entity, Teleport)
      end
      if velocity = entity[SetVelocity]?
        physics.velocity(body, velocity.linear * scale)
        world.remove(entity, SetVelocity)
      end
    end

    # Moves *body* to *position* in meters and returns the entity's body.
    private def teleport(physics : World, entity : Garnet::Entity, body : Body, position : Vector) : Body
      {% if World.has_method?(:teleport) %}
        physics.teleport(body, position)
        body
      {% else %}
        description = @owned[body]? || raise Error.new("Teleport needs a body created from a BodyDescription; Physics3D::World cannot move a borrowed body")
        moved = description.copy_with(position: position).create(physics)
        @owned[moved] = description
        @body_worlds[moved] = physics
        detach(entity, body)
        entity << BodyBinding.new(moved)
        attach(entity, moved)
        moved
      {% end %}
    end

    private def endpoint(body : Body) : Garnet::Entity?
      @entities[body]? || @tracked[body]? || @retired[body]?
    end

    # The collider entity of part *number* of *body*: a `Collider` part's
    # own entity, otherwise the body's.
    private def endpoint(body : Body, number : UInt32) : Garnet::Entity?
      @part_entities[{body, number}]? || @retired_parts[{body, number}]? || endpoint(body)
    end

    private def create(entity : Garnet::Entity, description : BodyDescription) : Nil
      if (binding = entity[BodyBinding]?) && !@owned.has_key?(binding.body)
        raise Error.new("Choose a BodyDescription or a borrowed BodyBinding, not both")
      end
      return if (binding = entity[BodyBinding]?) && @owned[binding.body]? == description
      body = create_body(entity, description)
      entity << BodyBinding.new(body)
    end

    private def create_body(entity : Garnet::Entity, description : BodyDescription) : Body
      simulation = physics(entity)
      body = description.create(simulation)
      @owned[body] = description
      @body_worlds[body] = simulation
      body
    end

    private def replace(entity : Garnet::Entity, previous : Body, description : BodyDescription) : Nil
      body = create_body(entity, description)
      detach(entity, previous)
      entity << BodyBinding.new(body)
      attach(entity, body)
    end

    private def release_description(world : Garnet::World, entity : Garnet::Entity) : Nil
      return if entity.dead?
      if (binding = entity[BodyBinding]?) && @owned.has_key?(binding.body)
        world.remove(entity, BodyBinding)
      end
    end

    private def attach(entity : Garnet::Entity, body : Body) : Nil
      physics = @body_worlds[body]? || world_containing(body)
      if (existing = @entities[body]?) && !existing.same?(entity)
        raise Error.new("Body is already bound to another entity")
      end
      pose = physics.pose(body) # Validates ownership and lifetime.
      @body_worlds[body] = physics
      @entities[body] = entity
      @bodies[entity] = body
      entity << Scene.local_pose(pose, @units_per_meter) unless entity[Garnet::Scene::Components::Pose3D]?
    end

    private def detach(entity : Garnet::Entity, body : Body) : Nil
      if @entities[body]?.same?(entity)
        @entities.delete(body)
        @retired[body] = entity
      end
      @bodies.delete(entity) if @bodies[entity]? == body
      physics = @body_worlds[body]?
      if @owned.delete(body) && physics && physics.includes?(body)
        physics.remove(body)
      end
      @body_worlds.delete(body) unless @entities.has_key?(body) || @owned.has_key?(body)
    end

    # The default world or space world holding a borrowed *body*.
    private def world_containing(body : Body) : World
      return physics if physics.includes?(body)
      @spaces.each_value { |space| return space if space.includes?(body) }
      physics # Raises the core's error for a stale or foreign body.
    end

    private def space_world(root : Garnet::Entity) : World
      @spaces[root] ||= World.new(physics.timestep, root[Space].gravity || @gravity)
    end

    # Removes the bodies of the space rooted at *root* and closes its world.
    private def close_space(root : Garnet::Entity) : Nil
      space = @spaces.delete(root) || return
      @body_worlds.select { |_, owner| owner.same?(space) }.each_key do |body|
        if entity = @entities.delete(body)
          @bodies.delete(entity) if @bodies[entity]? == body
          @retired[body] = entity
        end
        @owned.delete(body)
        @body_worlds.delete(body)
      end
      space.close
    end
  end
end
