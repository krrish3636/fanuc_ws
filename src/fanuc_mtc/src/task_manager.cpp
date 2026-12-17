// task_manager.cpp: the "brain" node (guide Chapter 9)
//
//   services (std_srvs/Trigger):  /fanuc/start_pick_place  run one cycle: every part in workcell.yaml order
//                                 /fanuc/stop              stop now (planning and motion)
//                                 /fanuc/home              arm to the SRDF pose "home"
//                                 /fanuc/open_gripper      gripper to "open"
//                                 /fanuc/close_gripper     gripper to "close"
//                                 /fanuc/reset_scene       parts back to their nests (MoveIt + Gazebo)
//   topic  (std_msgs/String):     /fanuc/status            what the brain is doing
//
// Long jobs run in a worker thread, so a service answers at once ("started") and you
// follow the progress on /fanuc/status.
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>
 
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/task_constructor/task.h>
#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <moveit_msgs/msg/planning_scene.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
 
#include "fanuc_mtc/pick_place_task.hpp"
#include "fanuc_mtc/workcell.hpp"
 
using namespace std::chrono_literals;
using Trigger = std_srvs::srv::Trigger;
namespace mtc = moveit::task_constructor;
 
namespace fanuc_mtc
{
 
class TaskManager
{
public:
  explicit TaskManager(const rclcpp::Node::SharedPtr& node) : node_(node), log_(node->get_logger())
  {
    readSettings();
 
    // The cell description: same file Gazebo was built from
    std::string workcell_file = param<std::string>("workcell_file", "");
    if (workcell_file.empty())
      workcell_file = ament_index_cpp::get_package_share_directory("fanuc_pick_place") + "/config/workcell.yaml";
    cell_ = loadWorkcell(workcell_file);
    RCLCPP_INFO(log_, "Workcell: %zu static objects, parts: %s", cell_.static_objects.size(), join(cell_.part_ids).c_str());
 
    // The robot (URDF + SRDF) from our parameters robot_description / robot_description_semantic
    // (keep the loader alive: it owns the IK plugins of the model)
    model_loader_ = std::make_unique<robot_model_loader::RobotModelLoader>(node_, "robot_description");
    model_ = model_loader_->getModel();
    if (!model_)
      throw std::runtime_error("could not load the robot model: is robot_description set?");
 
    status_pub_ = node_->create_publisher<std_msgs::msg::String>("/fanuc/status", 10);
    stop_motion_pub_ = node_->create_publisher<std_msgs::msg::String>("/trajectory_execution_event", 10);
    status_timer_ = node_->create_wall_timer(1s, [this] { publishStatus(); });
 
    addService("/fanuc/start_pick_place", [this] { return runCycle(); }, "pick and place cycle");
    addService("/fanuc/home", [this] { return runNamed(settings_.arm_group, settings_.home_pose); }, "home");
    addService("/fanuc/open_gripper", [this] { return runNamed(settings_.hand_group, settings_.open_pose); }, "open gripper");
    addService("/fanuc/close_gripper", [this] { return runNamed(settings_.hand_group, settings_.close_pose); }, "close gripper");
    addService("/fanuc/reset_scene", [this] { return resetScene(); }, "reset scene");
    stop_srv_ = node_->create_service<Trigger>(
        "/fanuc/stop", [this](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res) {
          stop(res);
        });
 
    // Put the cell into MoveIt's planning scene (in the worker: it waits for move_group).
    // With auto_start: true, run one cycle after that, once the controllers had time to start (Step 9).
    startJob("start-up", [this] {
      if (!loadScene())
        return false;
      if (!auto_start_)
        return true;
      setStatus("STARTING: first cycle in " + std::to_string(static_cast<int>(auto_start_delay_)) + " s");
      for (int i = 0; i < static_cast<int>(auto_start_delay_ * 10) && !stop_requested_; ++i)
        std::this_thread::sleep_for(100ms);
      return !stop_requested_ && runCycle();
    });
  }
 
  ~TaskManager()
  {
    stop_requested_ = true;
    if (worker_.joinable())
      worker_.join();
  }
 
private:
  // ------------------------------------------------------------------ settings
  template <typename T>
  T param(const std::string& name, const T& fallback)
  {
    T value;
    node_->get_parameter_or(name, value, fallback);
    return value;
  }
 
  void readSettings()
  {
    auto& s = settings_;
    s.arm_group = param("arm_group", s.arm_group);
    s.hand_group = param("hand_group", s.hand_group);
    s.eef = param("eef", s.eef);
    s.hand_frame = param("hand_frame", s.hand_frame);
    s.open_pose = param("open_pose", s.open_pose);
    s.close_pose = param("close_pose", s.close_pose);
    s.home_pose = param("home_pose", s.home_pose);
    s.arm_velocity = param("arm_velocity", s.arm_velocity);
    s.arm_acceleration = param("arm_acceleration", s.arm_acceleration);
    s.cartesian_velocity = param("cartesian_velocity", s.cartesian_velocity);
    s.gripper_velocity = param("gripper_velocity", s.gripper_velocity);
    s.approach_min = param("approach_min", s.approach_min);
    s.approach_max = param("approach_max", s.approach_max);
    s.lift_min = param("lift_min", s.lift_min);
    s.lift_max = param("lift_max", s.lift_max);
    s.lower_min = param("lower_min", s.lower_min);
    s.lower_max = param("lower_max", s.lower_max);
    s.retreat_min = param("retreat_min", s.retreat_min);
    s.retreat_max = param("retreat_max", s.retreat_max);
    s.finger_clearance = param("finger_clearance", s.finger_clearance);
    s.max_ik_solutions = static_cast<int>(param<int64_t>("max_ik_solutions", s.max_ik_solutions));
    s.connect_timeout = param("connect_timeout", s.connect_timeout);
    s.pick_support = param<std::vector<std::string>>("pick_support", { "pickup_fixture" });
    max_solutions_ = static_cast<size_t>(param<int64_t>("max_solutions", 5));
    return_home_each_part_ = param("return_home_each_part", false);
    return_home_at_end_ = param("return_home_at_end", true);
    gazebo_world_ = param<std::string>("gazebo_world", "");
    auto_start_ = param("auto_start", false);
    auto_start_delay_ = param("auto_start_delay", 10.0);
  }
 
  static std::string join(const std::vector<std::string>& v)
  {
    std::string out;
    for (const auto& s : v)
      out += (out.empty() ? "" : ", ") + s;
    return out;
  }
 
  // ------------------------------------------------------------------ status
  void setStatus(const std::string& text)
  {
    {
      std::lock_guard<std::mutex> lock(status_mutex_);
      status_ = text;
    }
    RCLCPP_INFO(log_, "[status] %s", text.c_str());
    publishStatus();
  }
 
  void publishStatus()
  {
    std_msgs::msg::String msg;
    {
      std::lock_guard<std::mutex> lock(status_mutex_);
      msg.data = status_;
    }
    status_pub_->publish(msg);
  }
 
  // ------------------------------------------------------------------ jobs (one at a time)
  void addService(const std::string& name, std::function<bool()> job, const std::string& label)
  {
    services_.push_back(node_->create_service<Trigger>(
        name, [this, job, label](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res) {
          res->success = startJob(label, job);
          res->message = res->success ? "started: " + label + " (watch /fanuc/status)" :
                                        "busy, try again when /fanuc/status says IDLE";
        }));
  }
 
  bool startJob(const std::string& label, std::function<bool()> job)
  {
    std::lock_guard<std::mutex> lock(job_mutex_);
    if (busy_)
      return false;
    if (worker_.joinable())
      worker_.join();
    busy_ = true;
    stop_requested_ = false;
    worker_ = std::thread([this, label, job] {
      bool ok = false;
      try
      {
        ok = job();
      }
      catch (const std::exception& e)
      {
        RCLCPP_ERROR(log_, "%s: %s", label.c_str(), e.what());
      }
      if (stop_requested_)
        setStatus("IDLE (stopped during: " + label + ")");
      else
        setStatus(ok ? "IDLE (done: " + label + ")" : "IDLE (FAILED: " + label + ", see the terminal)");
      busy_ = false;
    });
    return true;
  }
 
  void stop(std::shared_ptr<Trigger::Response> res)
  {
    stop_requested_ = true;
    {
      std::lock_guard<std::mutex> lock(task_mutex_);
      if (current_task_)
        current_task_->preempt();  // stops planning
    }
    std_msgs::msg::String msg;
    msg.data = "stop";
    stop_motion_pub_->publish(msg);  // move_group stops the running trajectory
    res->success = true;
    res->message = busy_ ? "stopping" : "nothing was running";
  }
 
  // Plan a task, then execute the best solution
  bool planAndExecute(mtc::Task& task, const std::string& label)
  {
    {
      std::lock_guard<std::mutex> lock(task_mutex_);
      current_task_ = &task;
    }
    struct Clear  // forget current_task_ however we leave this function
    {
      TaskManager* self;
      ~Clear()
      {
        std::lock_guard<std::mutex> lock(self->task_mutex_);
        self->current_task_ = nullptr;
      }
    } clear{ this };
 
    try
    {
      task.init();
    }
    catch (const mtc::InitStageException& e)
    {
      std::ostringstream os;
      os << e;
      RCLCPP_ERROR(log_, "%s: task setup is wrong:\n%s", label.c_str(), os.str().c_str());
      return false;
    }
    if (stop_requested_)
      return false;
 
    setStatus("RUNNING " + label + ": planning");
    auto t0 = std::chrono::steady_clock::now();
    task.plan(max_solutions_);
    double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    if (stop_requested_)
      return false;
    if (task.solutions().empty())
    {
      std::ostringstream os;
      task.explainFailure(os);
      RCLCPP_ERROR(log_, "%s: no plan found. Stages that failed:\n%s", label.c_str(), os.str().c_str());
      return false;
    }
    RCLCPP_INFO(log_, "%s: %zu solution(s) in %.1f s, best cost %.2f", label.c_str(), task.solutions().size(), secs,
                task.solutions().front()->cost());
 
    setStatus("RUNNING " + label + ": moving");
    auto result = task.execute(*task.solutions().front());
    if (result.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
    {
      RCLCPP_ERROR(log_, "%s: execution failed (MoveIt error code %d)", label.c_str(), result.val);
      return false;
    }
    return true;
  }
 
  // ------------------------------------------------------------------ the jobs
  bool runNamed(const std::string& group, const std::string& pose)
  {
    auto task = makeNamedPoseTask(node_, model_, group, pose, settings_);
    return planAndExecute(task, group + " -> " + pose);
  }
 
  bool runCycle()
  {
    auto& psi = sceneInterface();
    auto attached = psi.getAttachedObjects(cell_.part_ids);
    if (!attached.empty())
    {
      RCLCPP_ERROR(log_, "'%s' is still held by the gripper. Call /fanuc/reset_scene first.",
                   attached.begin()->first.c_str());
      return false;
    }
    auto objects = psi.getObjects(cell_.part_ids);
 
    const size_t n = cell_.part_ids.size();
    size_t done = 0;
    for (size_t i = 0; i < n; ++i)
    {
      if (stop_requested_)
        return false;
      const Part& part = cell_.parts.at(cell_.part_ids[i]);
      const std::string label = "part " + std::to_string(i + 1) + "/" + std::to_string(n) + " " + part.name;
 
      auto it = objects.find(part.name);
      if (it == objects.end())
      {
        RCLCPP_ERROR(log_, "%s is not in the planning scene. Call /fanuc/reset_scene.", part.name.c_str());
        return false;
      }
      const auto& p = it->second.pose.position;
      if (std::hypot(p.x - part.place_pose[0], p.y - part.place_pose[1]) < 0.02)
      {
        RCLCPP_WARN(log_, "%s is already on the pallet: skipped (call /fanuc/reset_scene to put it back)",
                    part.name.c_str());
        continue;
      }
 
      auto task = makePickPlaceTask(node_, model_, part, settings_, return_home_each_part_);
      if (!planAndExecute(task, label))
        return false;
      ++done;
      RCLCPP_INFO(log_, "%s placed", part.name.c_str());
    }
    if (return_home_at_end_ && !stop_requested_)
      if (!runNamed(settings_.arm_group, settings_.home_pose))
        return false;
    RCLCPP_INFO(log_, "Cycle finished: %zu part(s) placed", done);
    return true;
  }
 
  // Static objects always; parts only if MoveIt does not know them yet (they may be on the pallet)
  bool loadScene()
  {
    setStatus("STARTING: waiting for move_group");
    auto& psi = sceneInterface();
    auto objects = cell_.static_objects;
    auto colors = cell_.static_colors;
    auto known = psi.getObjects(cell_.part_ids);
    auto attached = psi.getAttachedObjects(cell_.part_ids);
    for (const auto& id : cell_.part_ids)
    {
      const Part& part = cell_.parts.at(id);
      colors.push_back(makeColor(id, part.color));
      if (!known.count(id) && !attached.count(id))
        objects.push_back(partObject(part, part.pick_pose));
    }
    if (!psi.applyCollisionObjects(objects, colors))
    {
      RCLCPP_ERROR(log_, "move_group did not accept the workcell objects");
      return false;
    }
    RCLCPP_INFO(log_, "Planning scene ready: %zu objects", objects.size());
    return true;
  }
 
  // Every part back to its nest: MoveIt first, then Gazebo (if gazebo_world is set)
  bool resetScene()
  {
    auto& psi = sceneInterface();
    moveit_msgs::msg::PlanningScene diff;
    diff.is_diff = true;
    diff.robot_state.is_diff = true;
    for (const auto& [id, aco] : psi.getAttachedObjects(cell_.part_ids))
    {
      moveit_msgs::msg::AttachedCollisionObject detach;
      detach.object.id = id;
      detach.link_name = aco.link_name;
      detach.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
      diff.robot_state.attached_collision_objects.push_back(detach);
    }
    for (const auto& id : cell_.part_ids)
    {
      const Part& part = cell_.parts.at(id);
      diff.world.collision_objects.push_back(partObject(part, part.pick_pose));
      diff.object_colors.push_back(makeColor(id, part.color));
    }
    if (!psi.applyPlanningScene(diff))
    {
      RCLCPP_ERROR(log_, "move_group did not accept the reset");
      return false;
    }
 
    if (!gazebo_world_.empty())
    {
      // The grasp bridge now sees "nothing attached" and detaches in Gazebo: give it a moment
      std::this_thread::sleep_for(1500ms);
      for (const auto& id : cell_.part_ids)
      {
        const Part& part = cell_.parts.at(id);
        const auto& q = part.pick_pose;
        std::ostringstream cmd;
        cmd << "ign service -s /world/" << gazebo_world_ << "/set_pose"
            << " --reqtype ignition.msgs.Pose --reptype ignition.msgs.Boolean --timeout 3000 --req '"
            << "name: \"" << id << "\", position: {x: " << q[0] << ", y: " << q[1] << ", z: " << q[2] + 0.002
            << "}, orientation: {x: 0, y: 0, z: " << std::sin(q[3] / 2) << ", w: " << std::cos(q[3] / 2)
            << "}' > /dev/null";
        if (std::system(cmd.str().c_str()) != 0)
          RCLCPP_WARN(log_, "Gazebo did not move %s (is Gazebo running?)", id.c_str());
      }
    }
    RCLCPP_INFO(log_, "All parts are back in their nests");
    return true;
  }
 
  moveit::planning_interface::PlanningSceneInterface& sceneInterface()
  {
    if (!psi_)
      psi_ = std::make_unique<moveit::planning_interface::PlanningSceneInterface>();
    return *psi_;
  }
 
  rclcpp::Node::SharedPtr node_;
  rclcpp::Logger log_;
  TaskSettings settings_;
  Workcell cell_;
  std::unique_ptr<robot_model_loader::RobotModelLoader> model_loader_;
  moveit::core::RobotModelPtr model_;
  size_t max_solutions_ = 5;
  bool return_home_each_part_ = false;
  bool return_home_at_end_ = true;
  std::string gazebo_world_;
  bool auto_start_ = false;
  double auto_start_delay_ = 10.0;
 
  std::unique_ptr<moveit::planning_interface::PlanningSceneInterface> psi_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_, stop_motion_pub_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  std::vector<rclcpp::Service<Trigger>::SharedPtr> services_;
  rclcpp::Service<Trigger>::SharedPtr stop_srv_;
 
  std::mutex status_mutex_, job_mutex_, task_mutex_;
  std::string status_ = "STARTING";
  std::thread worker_;
  std::atomic<bool> busy_{ false }, stop_requested_{ false };
  mtc::Task* current_task_ = nullptr;
};
 
}  // namespace fanuc_mtc
 
int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  // MTC's OMPL planner reads its settings (ompl.*) straight from this node's parameters
  options.automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<rclcpp::Node>("fanuc_task_manager", options);
 
  std::unique_ptr<fanuc_mtc::TaskManager> manager;
  try
  {
    manager = std::make_unique<fanuc_mtc::TaskManager>(node);
  }
  catch (const std::exception& e)
  {
    RCLCPP_FATAL(node->get_logger(), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
 
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  RCLCPP_INFO(node->get_logger(), "Task manager ready. Try: ros2 service call /fanuc/start_pick_place std_srvs/srv/Trigger");
  executor.spin();
  manager.reset();
  rclcpp::shutdown();
  return 0;
}
