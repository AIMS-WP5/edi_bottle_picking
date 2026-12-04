#pragma once

#include <manipulator_interface/manipulator_interface.h>
#include <rclcpp/rclcpp.hpp>

namespace edi_bottle_picking
{
// Clears the carried item ("object") that an earlier run left in move_group's planning scene.
// The applications attach "object" at each pick and do not always detach it (conveyor_feeding
// never does), so after a restart with move_group still running it is still on the tool. Until
// the visual tools stopped publishing full planning scenes at startup, that wipe cleared it.
// Detaching puts it back into the world; it is then removed there.
inline void clear_leftover_object(manipulator_interface::ManipulatorInterface& manipulator,
                                  const rclcpp::Logger& logger)
{
	auto& psi = manipulator.planning_scene_interface;
	if (!psi.getAttachedObjects({"object"}).empty()) {
		RCLCPP_WARN(logger, "startup: 'object' is still attached from an earlier run; detaching it");
		manipulator.detach_collision_object();
	}
	if (!psi.getObjects({"object"}).empty()) {
		RCLCPP_WARN(logger, "startup: removing 'object' left in the planning scene by an earlier run");
		manipulator.remove_collision_object();
	}
}
}  // namespace edi_bottle_picking
