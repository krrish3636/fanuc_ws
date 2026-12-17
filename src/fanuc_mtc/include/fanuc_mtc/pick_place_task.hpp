// pick_place_task.hpp: builds MoveIt Task Constructor (MTC) tasks (guide Chapter 9)
#pragma once
 
#include <string>
#include <vector>
 
#include <moveit/robot_model/robot_model.h>
#include <moveit/task_constructor/task.h>
#include <rclcpp/rclcpp.hpp>
 
#include "fanuc_mtc/workcell.hpp"
 
namespace fanuc_mtc
{
 
// All the knobs, read from config/task.yaml
struct TaskSettings
{
  std::string arm_group = "manipulator";
  std::string hand_group = "gripper";
  std::string eef = "gripper_ee";
  std::string hand_frame = "gripper_tcp";
  std::string open_pose = "open";
  std::string close_pose = "close";
  std::string home_pose = "home";
 
  double arm_velocity = 0.25;        // 0..1 of the joint speed limits
  double arm_acceleration = 0.25;
  double cartesian_velocity = 0.10;  // straight-line moves (approach / lift / lower / retreat)
  double gripper_velocity = 0.50;
 
  double approach_min = 0.08, approach_max = 0.15;  // metres, straight down onto the part
  double lift_min = 0.05, lift_max = 0.15;          // straight up with the part
  double lower_min = 0.05, lower_max = 0.15;        // straight down onto the pallet
  double retreat_min = 0.08, retreat_max = 0.15;    // straight up after letting go
  double finger_clearance = 0.001;                  // each finger stops this far from the part
 
  int max_ik_solutions = 4;
  double connect_timeout = 5.0;                     // seconds for each free-space (OMPL) move
  std::vector<std::string> pick_support;            // objects the part may touch while picked
};
 
// One full cycle for ONE part: open, move, approach, grasp, lift, move, lower, release, retreat (, home)
moveit::task_constructor::Task makePickPlaceTask(const rclcpp::Node::SharedPtr& node,
                                                 const moveit::core::RobotModelConstPtr& model,
                                                 const Part& part, const TaskSettings& s, bool return_home);
 
// A small task: move one group to a named pose from the SRDF (home, open, close ...)
moveit::task_constructor::Task makeNamedPoseTask(const rclcpp::Node::SharedPtr& node,
                                                 const moveit::core::RobotModelConstPtr& model,
                                                 const std::string& group, const std::string& pose,
                                                 const TaskSettings& s);
 
}  // namespace fanuc_mtc
