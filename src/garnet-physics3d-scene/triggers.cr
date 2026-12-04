require "../garnet-physics3d-scene"
require "garnet-scene-data"
require "garnet-scene-data/triggers"
require "garnet-input"

module Garnet::Physics3D::Scene
  # Runs authored `SceneData::TriggerZone`s on physics sensors, so trigger
  # zones and `Collider` sensors are one overlap system.
  #
  # Each zone gets a kinematic sensor body shaped like the zone (a sphere,
  # a box of `size`, or a cylinder of `radius` and `size.y` plus 1.5 units of
  # slack above and below), placed at the zone entity's world position and
  # rotation and following it. Each `SceneData::TriggerActor` is detected
  # through its own collider (a `Collider` on it or on an entity under it, or
  # a `BodyBinding`); an actor without one gets a small sensor probe at its
  # position. `TriggerEntered` and `TriggerExited` events from the physics
  # step then drive the zones:
  #
  # - an actor whose `tag` the zone accepts (`TriggerZone#matches_actor?`)
  #   entering an enabled zone fires `on_enter`, and leaving fires `on_exit`;
  #   disabling a zone with actors inside fires `on_exit`, and enabling it
  #   fires `on_enter`;
  # - a `once` zone fires `on_enter` (or `on_interact`) only the first time;
  # - pressing an actor's `interact_key` fires `on_interact` on the nearest
  #   enabled zone it is inside.
  #
  # A zone or actor that disappears (say, when a scene is replaced) leaves
  # without `on_exit`, and replacing the active scene forgets which `once`
  # zones fired. Transitions resolve when physics steps, in the next
  # `:update` after a fixed step. Needs `Plugin`; with `simulate: false`
  # nothing fires.
  #
  # Handlers receive a `SceneData::TriggerEvent` whose `zone_id` is the
  # zone's scene node id, or `"entity:<id>"` (see `Garnet::Entity#id`) for a
  # zone spawned at runtime.
  class TriggersPlugin
    include Garnet::Plugin

    # Radius, in scene units, of the probe given to actors without a collider.
    PROBE_RADIUS = 0.05_f32

    private class Zone
      getter body : Body
      getter physics : World
      property zone : SceneData::TriggerZone
      property matrix : Garnet::Math::Mat4

      def initialize(@body, @physics, @zone, @matrix)
      end
    end

    private record Probe, body : Body, physics : World
    private record Pending, link : SceneData::ActionLink(SceneData::TriggerEvent), event : SceneData::TriggerEvent

    @zones = Hash(Garnet::Entity, Zone).new.compare_by_identity
    @probes = Hash(Garnet::Entity, Probe).new.compare_by_identity
    # Live overlaps between zone and actor bodies, counted per collider pair,
    # keyed by zone and actor entity ids.
    @overlaps = {} of Tuple(UInt64, UInt64) => Int32
    @pairs = {} of Tuple(UInt64, UInt64) => Tuple(Garnet::Entity, Garnet::Entity)
    # Which actors are inside which enabled zones, keyed by entity ids.
    @inside = Set(Tuple(UInt64, UInt64)).new
    @fired_once = Set(String).new
    @active : SceneData::Instance? = nil
    @transforms = Garnet::Scene.new
    @plugin : Plugin? = nil

    def build(world : Garnet::World) : Nil
      world.on_remove(SceneData::TriggerZone) { |entity, _| remove_zone(entity) }
      world.on_remove(SceneData::TriggerActor) { |entity, _| remove_probe(entity) }
      world.schedule.add(:update, -900, name: "physics3d.triggers") { |current, _| update(current) }
    end

    def close(world : Garnet::World) : Nil
      @zones.keys.each { |entity| remove_zone(entity) }
      @probes.keys.each { |entity| remove_probe(entity) }
      reset
      @plugin = nil
    end

    # Forgets which actors are inside which zones and which `once` zones
    # fired, without firing anything.
    def reset : Nil
      @overlaps.clear
      @pairs.clear
      @inside.clear
      @fired_once.clear
    end

    # Whether an actor (any, or *actor*) is inside the zone with *zone_id*.
    def inside?(zone_id : String, *, actor : Garnet::Entity? = nil) : Bool
      @inside.any? do |(zone, visitor)|
        next false if actor && actor.id != visitor
        @pairs[{zone, visitor}]?.try { |(entity, _)| zone_id_for(entity) == zone_id } || false
      end
    end

    # The sensor body standing in for the zone on *entity*, if any.
    def zone_body?(entity : Garnet::Entity) : Body?
      @zones[entity]?.try(&.body)
    end

    private def update(world : Garnet::World) : Nil
      plugin = @plugin ||= world.plugin?(Plugin) || return
      instance = world.resource?(SceneData::ActiveScene).try(&.instance)
      unless instance.same?(@active)
        @active = instance
        @fired_once.clear
        @inside.clear
      end
      collect_overlaps(world, plugin)
      sync_zones(world, plugin)
      sync_probes(world, plugin)
      pending = [] of Pending
      fire_transitions(world, pending)
      interact(world, pending)
      pending.each { |fire| fire.link.call(fire.event) }
    end

    # Counts zone/actor overlaps from the step's sensor transitions.
    private def collect_overlaps(world : Garnet::World, plugin : Plugin) : Nil
      world.events(TriggerEntered) { |event| count(event.sensor, event.visitor, 1) }
      world.events(TriggerExited) { |event| count(event.sensor, event.visitor, -1) }
    end

    private def count(first : Garnet::Entity?, second : Garnet::Entity?, change : Int32) : Nil
      return unless first && second
      zone, actor = first, actor_of(second)
      unless zone[SceneData::TriggerZone]? && actor
        zone, actor = second, actor_of(first)
      end
      return if actor.nil? || zone[SceneData::TriggerZone]?.nil? || zone.same?(actor)
      key = {zone.id, actor.id}
      total = (@overlaps[key]? || 0) + change
      @pairs[key] = {zone, actor}
      if total > 0
        @overlaps[key] = total
      else
        @overlaps.delete(key)
      end
    end

    # The `TriggerActor` a collider entity belongs to: itself or an ancestor.
    private def actor_of(entity : Garnet::Entity) : Garnet::Entity?
      node = entity
      while node
        return node if node[SceneData::TriggerActor]?
        node = node.parent
      end
    end

    # Fires `on_enter` and `on_exit` for actors that came into or left
    # enabled zones since the last update.
    private def fire_transitions(world : Garnet::World, pending : Array(Pending)) : Nil
      now = @overlaps.keys.select! { |key| counts?(key) }.to_set
      (@inside - now).to_a.sort!.each do |key|
        zone_entity, actor = @pairs[key]? || next
        next if zone_entity.dead? || actor.dead?
        zone = zone_entity[SceneData::TriggerZone]? || next
        zone.on_exit.try { |link| pending << Pending.new(link, event(world, :exit, zone_entity, zone, actor)) }
      end
      (now - @inside).to_a.sort!.each { |key| enter(world, key, pending) }
      @inside = now
      @pairs.select! { |key, _| @overlaps.has_key?(key) || now.includes?(key) }
    end

    # Whether the overlap *key* puts an actor inside an enabled zone that
    # accepts its tag.
    private def counts?(key : Tuple(UInt64, UInt64)) : Bool
      zone_entity, actor = @pairs[key]
      return false if zone_entity.dead? || actor.dead?
      zone = zone_entity[SceneData::TriggerZone]? || return false
      tag = actor[SceneData::TriggerActor]?.try(&.tag) || return false
      zone.enabled? && zone.matches_actor?(tag)
    end

    private def enter(world : Garnet::World, key : Tuple(UInt64, UInt64), pending : Array(Pending)) : Nil
      zone_entity, actor = @pairs[key]
      zone = zone_entity[SceneData::TriggerZone]
      id = zone_id_for(zone_entity)
      return if zone.once? && @fired_once.includes?(id)
      link = zone.on_enter || return
      @fired_once << id if zone.once?
      pending << Pending.new(link, event(world, :enter, zone_entity, zone, actor))
    end

    # Fires `on_interact` on the nearest enabled zone each actor pressing
    # its interact key is inside.
    private def interact(world : Garnet::World, pending : Array(Pending)) : Nil
      devices = world.resource?(Garnet::Input::Devices) || return
      nearest = {} of UInt64 => Tuple(Float32, Garnet::Entity, Garnet::Entity)
      @inside.each do |key|
        zone_entity, actor = @pairs[key]
        zone = zone_entity[SceneData::TriggerZone]
        next unless zone.on_interact
        next if zone.once? && @fired_once.includes?(zone_id_for(zone_entity))
        settings = actor[SceneData::TriggerActor]
        next if settings.interact_key.empty?
        key_code = Garnet::Input::Key.parse?(settings.interact_key) || next
        next unless devices.keyboard.pressed?(key_code)
        distance = (@transforms.world_position_3d(zone_entity) - @transforms.world_position_3d(actor)).length
        best = nearest[actor.id]?
        nearest[actor.id] = {distance, zone_entity, actor} if best.nil? || distance < best[0]
      end
      nearest.keys.sort!.each do |actor_id|
        _, zone_entity, actor = nearest[actor_id]
        zone = zone_entity[SceneData::TriggerZone]
        link = zone.on_interact || next
        @fired_once << zone_id_for(zone_entity) if zone.once?
        pending << Pending.new(link, event(world, :interact, zone_entity, zone, actor))
      end
    end

    private def event(world : Garnet::World, phase : SceneData::TriggerPhase, zone_entity : Garnet::Entity,
                      zone : SceneData::TriggerZone, actor : Garnet::Entity) : SceneData::TriggerEvent
      SceneData::TriggerEvent.new(phase, zone_entity, zone_id_for(zone_entity), @transforms.world_position_3d(actor),
        actor: actor, instance: @active, tag: zone.tag, world: world)
    end

    # The zone's scene node id, or `"entity:<id>"`.
    private def zone_id_for(entity : Garnet::Entity) : String
      @active.try(&.node_id?(entity)) || entity[SceneData::SceneNode]?.try(&.id) || "entity:#{entity.id}"
    end

    # Creates, reshapes and moves zone sensors to match their entities.
    private def sync_zones(world : Garnet::World, plugin : Plugin) : Nil
      world.query(SceneData::TriggerZone) do |entity, zone|
        next if entity.dead?
        matrix = @transforms.world_transform_3d(entity)
        current = @zones[entity]?
        if current && same_volume?(current.zone, zone) && current.physics.includes?(current.body)
          current.zone = zone
          next if current.matrix == matrix
          position, orientation, _ = Plugin.decompose(matrix)
          current.physics.teleport(current.body, position * (1_f32 / plugin.units_per_meter), orientation)
          current.matrix = matrix
          next
        end
        # A reshaped zone's old sensor reports its exits next step and the
        # new one its entries, so overlaps carry over.
        remove_zone(entity, forget: false)
        physics = plugin.physics(entity)
        position, orientation, _ = Plugin.decompose(matrix)
        meters = 1_f32 / plugin.units_per_meter
        body = physics.compound(:kinematic, [zone_part(zone, meters)], at: position * meters, sensor: true)
        physics.teleport(body, position * meters, orientation)
        plugin.track(body, entity)
        @zones[entity] = Zone.new(body, physics, zone, matrix)
      end
    end

    private def same_volume?(first : SceneData::TriggerZone, second : SceneData::TriggerZone) : Bool
      first.shape == second.shape && first.radius == second.radius && first.size == second.size
    end

    private def zone_part(zone : SceneData::TriggerZone, meters : Float32) : ColliderPart
      case zone.shape
      in .sphere?
        ColliderPart.new(:sphere, Vector.new({zone.radius, 0.001_f32}.max * meters, 0_f32, 0_f32))
      in .box?
        size = zone.size
        ColliderPart.new(:box, Vector.new(size.x.abs, size.y.abs, size.z.abs) * (0.5_f32 * meters))
      in .cylinder?
        half = zone.size.y.abs * 0.5_f32 + 1.5_f32
        ColliderPart.new(:cylinder, Vector.new(half * meters, {zone.radius, 0.001_f32}.max * meters, 0_f32))
      end
    end

    # Gives actors without a collider a probe at their position.
    private def sync_probes(world : Garnet::World, plugin : Plugin) : Nil
      world.query(SceneData::TriggerActor) do |entity, _|
        next if entity.dead?
        if plugin.body?(entity)
          remove_probe(entity, forget: false)
          next
        end
        probe = @probes[entity]?
        meters = 1_f32 / plugin.units_per_meter
        position = @transforms.world_position_3d(entity) * meters
        if probe && probe.physics.includes?(probe.body)
          probe.physics.teleport(probe.body, position)
          next
        end
        physics = plugin.physics(entity)
        body = physics.sphere(:kinematic, PROBE_RADIUS * meters, at: position, sensor: true)
        plugin.track(body, entity)
        @probes[entity] = Probe.new(body, physics)
      end
    end

    private def remove_zone(entity : Garnet::Entity, *, forget : Bool = true) : Nil
      drop_pairs { |zone_id, _| entity.id? == zone_id } if forget
      zone = @zones.delete(entity) || return
      @plugin.try(&.untrack(zone.body))
      zone.physics.remove(zone.body) if !zone.physics.closed? && zone.physics.includes?(zone.body)
    end

    # Removes *entity*'s probe; unless it only switched to its own
    # collider, also forgets its overlaps.
    private def remove_probe(entity : Garnet::Entity, *, forget : Bool = true) : Nil
      drop_pairs { |_, actor_id| entity.id? == actor_id } if forget
      probe = @probes.delete(entity) || return
      @plugin.try(&.untrack(probe.body))
      probe.physics.remove(probe.body) if !probe.physics.closed? && probe.physics.includes?(probe.body)
    end

    # Forgets overlaps, silently, for pairs the block selects.
    private def drop_pairs(& : UInt64, UInt64 -> Bool) : Nil
      gone = @pairs.keys.select { |(zone, actor)| yield zone, actor }
      gone.each do |key|
        @overlaps.delete(key)
        @pairs.delete(key)
        @inside.delete(key)
      end
    end
  end
end
