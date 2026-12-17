// pick_place_task.cpp: the stages of one pick-and-place, built with MoveIt Task Constructor
#include "fanuc_mtc/pick_place_task.hpp"
 
#include <algorithm>
#include <cmath>
#include <map>
 
#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.h>
 
namespace fanuc_mtc
{
namespace mtc = moveit::task_constructor;
 
namespace
{
// Gripper links that may touch the part: the finger links and the link they slide on
std::vector<std::string> handLinks(const moveit::core::RobotModelConstPtr& model, const std::string& hand_group)
{
  std::vector<std::string> links;
  const auto* jmg = model->getJointModelGroup(hand_group);
  if (!jmg)
    return links;
  for (const auto* link : jmg->getLinkModels())
  {
    links.push_back(link->getName());
    const auto* parent = link->getParentLinkModel();
    if (parent && !parent->getShapes().empty() &&
        std::find(links.begin(), links.end(), parent->getName()) == links.end())
      links.push_back(parent->getName());
  }
  return links;
}
 
// Normal MoveIt timing (TOTG), then make sure every point comes strictly after the one before.
// On a tiny or zero move (e.g. "open" when already open) TOTG can give two points the same time,
// and the controller rejects that ("Time between points ... is not strictly increasing").
class SafeTiming : public trajectory_processing::TimeParameterization
{
public:
  bool computeTimeStamps(robot_trajectory::RobotTrajectory& traj, const double v = 1.0,
                         const double a = 1.0) const override
  {
    return totg_.computeTimeStamps(traj, v, a) && fix(traj);
  }
  bool computeTimeStamps(robot_trajectory::RobotTrajectory& traj, const std::unordered_map<std::string, double>& v,
                         const std::unordered_map<std::string, double>& a) const override
  {
    return totg_.computeTimeStamps(traj, v, a) && fix(traj);
  }
 
private:
  static bool fix(robot_trajectory::RobotTrajectory& traj)
  {
    for (size_t i = 1; i < traj.getWayPointCount(); ++i)
      if (traj.getWayPointDurationFromPrevious(i) < 0.001)
        traj.setWayPointDurationFromPrevious(i, 0.001);
    return true;
  }
  trajectory_processing::TimeOptimalTrajectoryGeneration totg_;
};
 
// Straight joint-space moves (the fingers)
std::shared_ptr<moveit::task_constructor::solvers::JointInterpolationPlanner> fingerPlanner(double speed)
{
  auto p = std::make_shared<moveit::task_constructor::solvers::JointInterpolationPlanner>();
  p->setMaxVelocityScalingFactor(speed);
  p->setMaxAccelerationScalingFactor(speed);
  p->setTimeParameterization(std::make_shared<SafeTiming>());
  return p;
}
 
// Finger joint targets that leave finger_clearance on each side of the part
std::map<std::string, double> closeGoal(const moveit::core::RobotModelConstPtr& model, const TaskSettings& s,
                                        const Part& part)
{
  std::map<std::string, double> goal;
  const auto* jmg = model->getJointModelGroup(s.hand_group);
  for (const auto* joint : jmg->getActiveJointModels())
  {
    const auto& bounds = joint->getVariableBounds()[0];
    // our gripper: gap between the fingers = 2 x q
    double q = part.grasp_width / 2.0 + s.finger_clearance;
    goal[joint->getName()] = std::clamp(q, bounds.min_position_, bounds.max_position_);
  }
  return goal;
}
 
// Gazebo reports joint positions with tiny physics errors, e.g. a finger at 0.0502 when its limit
// is 0.050. MoveIt then refuses to plan from there ("Start state is out of bounds!").
// This stage, right after "current state", pulls every joint back inside its limits.
// The change is far smaller than the start tolerance of the controllers (0.01).
mtc::Stage::pointer clampToLimits()
{
  auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("clamp to joint limits");
  stage->setCallback([](const planning_scene::PlanningScenePtr& scene, const mtc::PropertyMap&) {
    auto& state = scene->getCurrentStateNonConst();
    state.enforceBounds();
    state.update();
  });
  return stage;
}
 
geometry_msgs::msg::Vector3Stamped direction(const std::string& frame, double x, double y, double z)
{
  geometry_msgs::msg::Vector3Stamped v;
  v.header.frame_id = frame;
  v.vector.x = x;
  v.vector.y = y;
  v.vector.z = z;
  return v;
}
}  // namespace
 
mtc::Task makePickPlaceTask(const rclcpp::Node::SharedPtr& node, const moveit::core::RobotModelConstPtr& model,
                            const Part& part, const TaskSettings& s, bool return_home)
{
  mtc::Task task;
  task.stages()->setName("pick_place_" + part.name);
  task.setRobotModel(model);
 
  // Properties every stage can inherit
  task.setProperty("group", s.arm_group);
  task.setProperty("eef", s.eef);
  task.setProperty("hand", s.hand_group);
  task.setProperty("ik_frame", s.hand_frame);
 
  // ---- planners ----
  // OMPL for free moves through the cell
  auto sampling = std::make_shared<mtc::solvers::PipelinePlanner>(node, "ompl");
  sampling->setMaxVelocityScalingFactor(s.arm_velocity);
  sampling->setMaxAccelerationScalingFactor(s.arm_acceleration);
  // Straight joint-space line for the fingers
  auto interpolation = fingerPlanner(s.gripper_velocity);
  // Straight Cartesian lines for approach, lift, lower, retreat
  auto cartesian = std::make_shared<mtc::solvers::CartesianPath>();
  cartesian->setMaxVelocityScalingFactor(s.cartesian_velocity);
  cartesian->setMaxAccelerationScalingFactor(s.cartesian_velocity);
  cartesian->setStepSize(0.005);
 
  const auto hand_links = handLinks(model, s.hand_group);
 
  // 1. Where is the robot now? (asks move_group for the live planning scene)
  auto current = std::make_unique<mtc::stages::CurrentState>("current state");
  mtc::Stage* current_ptr = current.get();
  task.add(std::move(current));
  task.add(clampToLimits());
 
  // 2. Open the gripper
  {
    auto stage = std::make_unique<mtc::stages::MoveTo>("open hand", interpolation);
    stage->setGroup(s.hand_group);
    stage->setGoal(s.open_pose);
    task.add(std::move(stage));
  }
 
  // 3. Free move to above the part (OMPL fills the gap between "open hand" and "pick")
  {
    auto stage = std::make_unique<mtc::stages::Connect>(
        "move to pick", mtc::stages::Connect::GroupPlannerVector{ { s.arm_group, sampling } });
    stage->setTimeout(s.connect_timeout);
    stage->properties().configureInitFrom(mtc::Stage::PARENT);
    task.add(std::move(stage));
  }
 
  // 4. Pick
  mtc::Stage* closed_ptr = nullptr;  // the place stages start from the "gripper closed" state
  {
    auto pick = std::make_unique<mtc::SerialContainer>("pick " + part.name);
    task.properties().exposeTo(pick->properties(), { "eef", "hand", "group", "ik_frame" });
    pick->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "hand", "group", "ik_frame" });
 
    // 4a. Approach: straight down along the TCP z-axis (the fingers point down)
    {
      auto stage = std::make_unique<mtc::stages::MoveRelative>("approach", cartesian);
      stage->properties().set("marker_ns", "approach");
      stage->properties().set("link", s.hand_frame);
      stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
      stage->setMinMaxDistance(s.approach_min, s.approach_max);
      stage->setDirection(direction(s.hand_frame, 0.0, 0.0, 1.0));
      pick->insert(std::move(stage));
    }
 
    // 4b. Grasp poses: the part frame turned about its z-axis every grasp_yaw_step, + IK
    {
      auto gen = std::make_unique<mtc::stages::GenerateGraspPose>("generate grasp pose");
      gen->properties().configureInitFrom(mtc::Stage::PARENT);
      gen->properties().set("marker_ns", "grasp_pose");
      gen->setPreGraspPose(s.open_pose);
      gen->setObject(part.name);
      gen->setAngleDelta(part.grasp_yaw_step);
      gen->setMonitoredStage(current_ptr);
 
      // Where the TCP sits relative to the part frame (bottom-face centre):
      // grasp_height above it, z-axis pointing down, fingers closing along the part's y (its width).
      // ik_frame = TCP * T must land on the part frame, so T = (fingertip -> part frame):
      Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
      T.translation() = Eigen::Vector3d(0.0, 0.0, part.grasp_height);
      T.linear() = Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitY()).toRotationMatrix();
 
      auto ik = std::make_unique<mtc::stages::ComputeIK>("grasp pose IK", std::move(gen));
      ik->setMaxIKSolutions(static_cast<uint32_t>(s.max_ik_solutions));
      ik->setMinSolutionDistance(1.0);
      ik->setIKFrame(T, s.hand_frame);
      ik->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });
      ik->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
      pick->insert(std::move(ik));
    }
 
    // 4c. Fingers may touch the part, and the part may touch its nest
    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("allow collisions");
      stage->allowCollisions(part.name, hand_links, true);
      if (!s.pick_support.empty())
        stage->allowCollisions(part.name, s.pick_support, true);
      pick->insert(std::move(stage));
    }
 
    // 4d. Attach the part to the TCP in MoveIt (the grasp bridge then attaches it in Gazebo).
    //     We attach BEFORE closing so Gazebo has the whole finger move to catch up.
    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("attach " + part.name);
      stage->attachObject(part.name, s.hand_frame);
      pick->insert(std::move(stage));
    }
 
    // 4e. Close the fingers to the part's width (+ a little clearance)
    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("close hand", interpolation);
      stage->setGroup(s.hand_group);
      stage->setGoal(closeGoal(model, s, part));
      closed_ptr = stage.get();
      pick->insert(std::move(stage));
    }
 
    // 4f. Lift straight up
    {
      auto stage = std::make_unique<mtc::stages::MoveRelative>("lift", cartesian);
      stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
      stage->properties().set("marker_ns", "lift");
      stage->properties().set("link", s.hand_frame);
      stage->setMinMaxDistance(s.lift_min, s.lift_max);
      stage->setDirection(direction("world", 0.0, 0.0, 1.0));
      pick->insert(std::move(stage));
    }
 
    // 4g. The part is off its nest: touching the nest is a collision again
    if (!s.pick_support.empty())
    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("forbid nest collisions");
      stage->allowCollisions(part.name, s.pick_support, false);
      pick->insert(std::move(stage));
    }
 
    task.add(std::move(pick));
  }
 
  // 5. Free move with the part to above the pallet
  {
    auto stage = std::make_unique<mtc::stages::Connect>(
        "move to place", mtc::stages::Connect::GroupPlannerVector{ { s.arm_group, sampling } });
    stage->setTimeout(s.connect_timeout);
    stage->properties().configureInitFrom(mtc::Stage::PARENT);
    task.add(std::move(stage));
  }
 
  // 6. Place
  {
    auto place = std::make_unique<mtc::SerialContainer>("place " + part.name);
    task.properties().exposeTo(place->properties(), { "eef", "hand", "group" });
    place->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "hand", "group" });
 
    // 6a. Lower straight down onto the pallet
    {
      auto stage = std::make_unique<mtc::stages::MoveRelative>("lower", cartesian);
      stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
      stage->properties().set("marker_ns", "lower");
      stage->properties().set("link", s.hand_frame);
      stage->setMinMaxDistance(s.lower_min, s.lower_max);
      stage->setDirection(direction("world", 0.0, 0.0, -1.0));
      place->insert(std::move(stage));
    }
 
    // 6b. Place pose of the PART frame (bottom-face centre) + IK
    {
      auto gen = std::make_unique<mtc::stages::GeneratePlacePose>("generate place pose");
      gen->properties().configureInitFrom(mtc::Stage::PARENT);
      gen->properties().set("marker_ns", "place_pose");
      gen->setObject(part.name);
 
      geometry_msgs::msg::PoseStamped target;
      target.header.frame_id = "world";
      target.pose.position.x = part.place_pose.at(0);
      target.pose.position.y = part.place_pose.at(1);
      target.pose.position.z = part.place_pose.at(2);
      target.pose.orientation.z = std::sin(part.place_pose.at(3) / 2.0);
      target.pose.orientation.w = std::cos(part.place_pose.at(3) / 2.0);
      gen->setPose(target);
      gen->setMonitoredStage(closed_ptr);  // start from "holding the part"
 
      auto ik = std::make_unique<mtc::stages::ComputeIK>("place pose IK", std::move(gen));
      ik->setMaxIKSolutions(static_cast<uint32_t>(s.max_ik_solutions));
      ik->setMinSolutionDistance(1.0);
      ik->setIKFrame(part.name);  // solve IK so that the PART lands on the target
      ik->properties().configureInitFrom(mtc::Stage::PARENT, { "eef", "group" });
      ik->properties().configureInitFrom(mtc::Stage::INTERFACE, { "target_pose" });
      place->insert(std::move(ik));
    }
 
    // 6c. Open the fingers
    {
      auto stage = std::make_unique<mtc::stages::MoveTo>("open hand", interpolation);
      stage->setGroup(s.hand_group);
      stage->setGoal(s.open_pose);
      place->insert(std::move(stage));
    }
 
    // 6d. Fingers and part: collisions count again
    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("forbid collisions");
      stage->allowCollisions(part.name, hand_links, false);
      place->insert(std::move(stage));
    }
 
    // 6e. Detach: the part stays on the pallet (MoveIt and, through the bridge, Gazebo)
    {
      auto stage = std::make_unique<mtc::stages::ModifyPlanningScene>("detach " + part.name);
      stage->detachObject(part.name, s.hand_frame);
      place->insert(std::move(stage));
    }
 
    // 6f. Retreat straight up (TCP -z)
    {
      auto stage = std::make_unique<mtc::stages::MoveRelative>("retreat", cartesian);
      stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
      stage->properties().set("marker_ns", "retreat");
      stage->properties().set("link", s.hand_frame);
      stage->setMinMaxDistance(s.retreat_min, s.retreat_max);
      stage->setDirection(direction(s.hand_frame, 0.0, 0.0, -1.0));
      place->insert(std::move(stage));
    }
 
    task.add(std::move(place));
  }
 
  // 7. Optionally go home
  if (return_home)
  {
    auto stage = std::make_unique<mtc::stages::MoveTo>("return home", sampling);
    stage->properties().configureInitFrom(mtc::Stage::PARENT, { "group" });
    stage->setGoal(s.home_pose);
    task.add(std::move(stage));
  }
 
  return task;
}
 
mtc::Task makeNamedPoseTask(const rclcpp::Node::SharedPtr& node, const moveit::core::RobotModelConstPtr& model,
                            const std::string& group, const std::string& pose, const TaskSettings& s)
{
  mtc::Task task;
  task.stages()->setName(group + "_to_" + pose);
  task.setRobotModel(model);
  task.setProperty("group", group);
 
  mtc::solvers::PlannerInterfacePtr planner;
  if (group == s.hand_group)
  {
    planner = fingerPlanner(s.gripper_velocity);
  }
  else
  {
    auto p = std::make_shared<mtc::solvers::PipelinePlanner>(node, "ompl");
    p->setMaxVelocityScalingFactor(s.arm_velocity);
    p->setMaxAccelerationScalingFactor(s.arm_acceleration);
    planner = p;
  }
 
  task.add(std::make_unique<mtc::stages::CurrentState>("current state"));
  task.add(clampToLimits());
  auto stage = std::make_unique<mtc::stages::MoveTo>("move " + group + " to " + pose, planner);
  stage->setGroup(group);
  stage->setGoal(pose);
  task.add(std::move(stage));
  return task;
}
 
}  // namespace fanuc_mtc
