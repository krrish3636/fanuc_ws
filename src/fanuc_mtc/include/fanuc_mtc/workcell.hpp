// workcell.hpp: reads fanuc_pick_place/config/workcell.yaml (the ONE description of the cell)
// and turns it into MoveIt collision objects.
#pragma once
 
#include <map>
#include <string>
#include <vector>
 
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/object_color.hpp>
 
namespace fanuc_mtc
{
 
// One part we pick and place
struct Part
{
  std::string name;
  std::string shape;            // "box" or "cylinder"
  std::vector<double> size;     // box: [x, y, z]
  double radius = 0.0;          // cylinder
  double length = 0.0;          // cylinder height
  double grasp_height = 0.03;   // fingertips this high above the bottom face
  double grasp_width = 0.05;    // distance between the jaws when holding it
  double grasp_yaw_step = 3.14159265;
  std::vector<double> pick_pose;   // [x, y, z, yaw]  (z = bottom face)
  std::vector<double> place_pose;  // [x, y, z, yaw]
  std::vector<double> color{ 0.8, 0.8, 0.8 };
 
  double height() const { return shape == "cylinder" ? length : size.at(2); }
};
 
// Everything in the cell
struct Workcell
{
  std::vector<moveit_msgs::msg::CollisionObject> static_objects;  // table, fixture, pallet, fences...
  std::vector<moveit_msgs::msg::ObjectColor> static_colors;
  std::vector<std::string> part_ids;                              // the order of one cycle
  std::map<std::string, Part> parts;
};
 
// Reads the yaml file. Throws std::runtime_error with a clear message if something is missing.
Workcell loadWorkcell(const std::string& yaml_path, const std::string& frame_id = "world");
 
// A part as a MoveIt collision object, standing at pose [x, y, z, yaw] (z = bottom face).
moveit_msgs::msg::CollisionObject partObject(const Part& part, const std::vector<double>& pose,
                                             const std::string& frame_id = "world");
 
moveit_msgs::msg::ObjectColor makeColor(const std::string& id, const std::vector<double>& rgb);
 
}  // namespace fanuc_mtc
