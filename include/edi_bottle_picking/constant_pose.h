#ifndef CONSTANT_POSE_H_
#define CONSTANT_POSE_H_

#include <rclcpp/rclcpp.hpp>
#include <cstdio>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_visual_tools/moveit_visual_tools.h>

#include <moveit/trajectory_processing/time_optimal_trajectory_generation.h>
#include <moveit/trajectory_processing/iterative_spline_parameterization.h>
#include <moveit/trajectory_processing/iterative_time_parameterization.h>

#include "control_msgs/action/gripper_command.hpp"
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/transform_listener.h>

#include <manipulator_interface/manipulator_interface.h>
#include <edi_bottle_picking/constant_pose_utils.h>

#include "yaml-cpp/yaml.h"
#include <string>

typedef boost::shared_ptr<moveit::planning_interface::MoveGroupInterface> MoveGroupPtr;
typedef boost::shared_ptr<tf2_ros::TransformListener> tfListenerPtr;
typedef boost::shared_ptr<tf2_ros::Buffer> tfBufferPtr;

typedef rclcpp_action::ClientGoalHandle<control_msgs::action::GripperCommand> GoalHandleGripper;

namespace constant_pose
{
	class ConstantPose
	{
	public:
		ConstantPose()
		{
			node_options.use_intra_process_comms(false);
			node_options.automatically_declare_parameters_from_overrides(true);
			node_ = std::make_shared<rclcpp::Node>("constant_pose_node", node_options);

			moveit_visual_tools_.reset(new moveit_visual_tools::MoveItVisualTools(node_, "base_link", "/moveit_visual_markers"));
			// No loadPlanningSceneMonitor(): its monitor publishes a full (empty-world) scene on
			// /planning_scene that move_group applies, removing every collision object added before
			// this node started (add_pad's base_table). These tools only draw markers.
			moveit_visual_tools_->loadMarkerPub(true);
			moveit_visual_tools_->waitForMarkerSub();
			moveit_visual_tools_->loadRobotStatePub("display_robot_state");
			moveit_visual_tools_->setManualSceneUpdating();
			moveit_visual_tools_->loadRemoteControl();
			moveit_visual_tools_->deleteAllMarkers();

		}

		// ~ConstantPose(); // Destructor
		
		rclcpp::NodeOptions node_options;
		rclcpp::Node::SharedPtr node_;
		moveit_visual_tools::MoveItVisualToolsPtr moveit_visual_tools_;

		MoveGroupPtr move_group_ptr;
		rclcpp_action::Client<control_msgs::action::GripperCommand>::SharedPtr gripper_action_client_ptr;
		
		tfBufferPtr tf_buffer_ptr;
		tfListenerPtr tf_listener_ptr;		
	};
}


#endif /* CONSTANT_POSE_H_ */