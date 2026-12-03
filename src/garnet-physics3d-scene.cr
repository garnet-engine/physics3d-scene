require "garnet-physics3d"
require "garnet-scene"

module Garnet::Physics3D::Scene
  # Associates a scene entity with a body.
  #
  # With `Plugin` installed, the body's pose is written to the entity's
  # `Scene::Components::Pose3D` each fixed step. A binding added by the game
  # borrows the body; the plugin adds one for each `BodyDescription` and owns
  # that body.
  struct BodyBinding < Garnet::Component
    getter body : Body

    def initialize(@body)
    end
  end

  # Publishes poses on the container's direct children with a `BodyBinding`.
  #
  # Writes `Scene::Components::Pose3D`, so an authored `Transform3D` on the
  # bound entity is preserved as a visual offset. Prefer `Plugin`.
  def self.sync(container : Garnet::Entity, physics : World | Frame, units_per_meter : Float32 = 1_f32) : Nil
    unless !container.dead? && units_per_meter.finite? && units_per_meter > 0
      raise ArgumentError.new("Expected a live physics container and positive scene units per meter")
    end
    updates = container.children.compact_map do |node|
      binding = node[BodyBinding]?
      next unless binding && !node.dead?
      pose = physics.pose(binding.body)
      {node, local_pose(pose, units_per_meter)}
    end
    updates.each { |node, transform| node << transform }
  end

  # Converts a body pose to a `Transform3D` component. Prefer `.local_pose`.
  def self.local_transform(pose : Garnet::Math::Transform3D, scale : Float32)
    Garnet::Scene::Components::Transform3D.new(position: pose.position * scale, orientation: pose.orientation)
  end

  # Converts a body pose in meters to a `Scene::Components::Pose3D` in scene units.
  def self.local_pose(pose : Garnet::Math::Transform3D, scale : Float32) : Garnet::Scene::Components::Pose3D
    Garnet::Scene::Components::Pose3D.new(Garnet::Math::Transform3D.new(pose.position * scale, pose.orientation).matrix)
  end
end

require "./simulation"
require "./collider"
require "./obstacles"
require "./plugin"
require "./colliders"
