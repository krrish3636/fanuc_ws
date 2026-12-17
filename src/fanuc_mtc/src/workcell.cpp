// workcell.cpp: workcell.yaml -> MoveIt collision objects
#include "fanuc_mtc/workcell.hpp"
 
#include <cmath>
#include <stdexcept>
 
#include <shape_msgs/msg/solid_primitive.hpp>
#include <yaml-cpp/yaml.h>
 
namespace fanuc_mtc
{
namespace
{
std::vector<double> readList(const YAML::Node& node, const std::string& key, size_t n, const std::string& where)
{
  if (!node[key])
    throw std::runtime_error("workcell.yaml: '" + where + "' has no '" + key + "'");
  auto v = node[key].as<std::vector<double>>();
  if (v.size() != n)
    throw std::runtime_error("workcell.yaml: '" + where + "." + key + "' needs " + std::to_string(n) + " numbers");
  return v;
}
 
geometry_msgs::msg::Quaternion yawToQuaternion(double yaw)
{
  geometry_msgs::msg::Quaternion q;
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(yaw / 2.0);
  q.w = std::cos(yaw / 2.0);
  return q;
}
}  // namespace
 
moveit_msgs::msg::ObjectColor makeColor(const std::string& id, const std::vector<double>& rgb)
{
  moveit_msgs::msg::ObjectColor c;
  c.id = id;
  c.color.r = static_cast<float>(rgb.at(0));
  c.color.g = static_cast<float>(rgb.at(1));
  c.color.b = static_cast<float>(rgb.at(2));
  c.color.a = 1.0f;
  return c;
}
 
moveit_msgs::msg::CollisionObject partObject(const Part& part, const std::vector<double>& pose,
                                             const std::string& frame_id)
{
  moveit_msgs::msg::CollisionObject obj;
  obj.id = part.name;
  obj.header.frame_id = frame_id;
  obj.operation = moveit_msgs::msg::CollisionObject::ADD;
 
  // The object's own frame = middle of the bottom face, turned by yaw.
  // MTC grasps and places relative to THIS frame.
  obj.pose.position.x = pose.at(0);
  obj.pose.position.y = pose.at(1);
  obj.pose.position.z = pose.at(2);
  obj.pose.orientation = yawToQuaternion(pose.at(3));
 
  shape_msgs::msg::SolidPrimitive shape;
  if (part.shape == "cylinder")
  {
    shape.type = shape_msgs::msg::SolidPrimitive::CYLINDER;
    shape.dimensions = { part.length, part.radius };  // [height, radius]
  }
  else
  {
    shape.type = shape_msgs::msg::SolidPrimitive::BOX;
    shape.dimensions.assign(part.size.begin(), part.size.end());
  }
  // A primitive is centred on its pose, so lift it by half its height
  geometry_msgs::msg::Pose shape_pose;
  shape_pose.position.z = part.height() / 2.0;
  shape_pose.orientation.w = 1.0;
 
  obj.primitives.push_back(shape);
  obj.primitive_poses.push_back(shape_pose);
  return obj;
}
 
Workcell loadWorkcell(const std::string& yaml_path, const std::string& frame_id)
{
  YAML::Node root;
  try
  {
    root = YAML::LoadFile(yaml_path);
  }
  catch (const std::exception& e)
  {
    throw std::runtime_error("cannot read " + yaml_path + ": " + e.what());
  }
 
  Workcell cell;
 
  // ---- static boxes: table, fixture, pallet, fences ... ----
  const YAML::Node wc = root["workcell"];
  if (!wc || !wc["objects"])
    throw std::runtime_error("workcell.yaml: missing 'workcell.objects'");
  for (const auto& id_node : wc["objects"])
  {
    const std::string id = id_node.as<std::string>();
    const YAML::Node o = wc[id];
    if (!o)
      throw std::runtime_error("workcell.yaml: object '" + id + "' is listed but not described");
    auto p = readList(o, "position", 3, id);
    auto s = readList(o, "size", 3, id);
 
    moveit_msgs::msg::CollisionObject obj;
    obj.id = id;
    obj.header.frame_id = frame_id;
    obj.operation = moveit_msgs::msg::CollisionObject::ADD;
    obj.pose.position.x = p[0];
    obj.pose.position.y = p[1];
    obj.pose.position.z = p[2];
    obj.pose.orientation.w = 1.0;
    shape_msgs::msg::SolidPrimitive box;
    box.type = shape_msgs::msg::SolidPrimitive::BOX;
    box.dimensions.assign(s.begin(), s.end());
    geometry_msgs::msg::Pose identity;
    identity.orientation.w = 1.0;
    obj.primitives.push_back(box);
    obj.primitive_poses.push_back(identity);
    cell.static_objects.push_back(obj);
 
    if (o["color"])
      cell.static_colors.push_back(makeColor(id, readList(o, "color", 3, id)));
  }
 
  // ---- parts ----
  const YAML::Node parts = root["parts"];
  if (!parts || !parts["ids"])
    throw std::runtime_error("workcell.yaml: missing 'parts.ids'");
  for (const auto& id_node : parts["ids"])
  {
    Part part;
    part.name = id_node.as<std::string>();
    const YAML::Node n = parts[part.name];
    if (!n)
      throw std::runtime_error("workcell.yaml: part '" + part.name + "' is listed but not described");
    part.shape = n["shape"] ? n["shape"].as<std::string>() : "box";
    if (part.shape == "cylinder")
    {
      part.radius = n["radius"].as<double>();
      part.length = n["length"].as<double>();
    }
    else
    {
      part.size = readList(n, "size", 3, part.name);
    }
    part.grasp_height = n["grasp_height"].as<double>(part.grasp_height);
    part.grasp_width = n["grasp_width"].as<double>(part.grasp_width);
    part.grasp_yaw_step = n["grasp_yaw_step"].as<double>(part.grasp_yaw_step);
    part.pick_pose = readList(n, "pick_pose", 4, part.name);
    part.place_pose = readList(n, "place_pose", 4, part.name);
    if (n["color"])
      part.color = readList(n, "color", 3, part.name);
 
    cell.part_ids.push_back(part.name);
    cell.parts[part.name] = part;
  }
  return cell;
}
 
}  // namespace fanuc_mtc
