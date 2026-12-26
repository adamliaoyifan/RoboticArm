// Offline ROS codec. Keep each voxel partition a separate native collision object.
#include <cstring>
#include <stdexcept>
#include <string>

#include <moveit_msgs/msg/planning_scene.hpp>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>

namespace {
namespace py = pybind11;
using Scene = moveit_msgs::msg::PlanningScene;
using Primitive = shape_msgs::msg::SolidPrimitive;
using Object = moveit_msgs::msg::CollisionObject;
using Matrix = py::array_t<double, py::array::c_style>;

Scene decode(const std::string &cdr) {
  rclcpp::SerializedMessage bytes(cdr.size());
  auto &raw = bytes.get_rcl_serialized_message();
  std::memcpy(raw.buffer, cdr.data(), cdr.size());
  raw.buffer_length = cdr.size();
  Scene result;
  rclcpp::Serialization<Scene>().deserialize_message(&bytes, &result);
  return result;
}

py::bytes encode(const Scene &scene) {
  rclcpp::SerializedMessage bytes;
  rclcpp::Serialization<Scene>().serialize_message(&scene, &bytes);
  const auto &raw = bytes.get_rcl_serialized_message();
  return py::bytes(reinterpret_cast<const char *>(raw.buffer), raw.buffer_length);
}

// Rows are world XYZ, quaternion XYZW and dimensions along the local axes.
py::bytes append(const std::string &cdr, const std::string &prefix, const Matrix &rows) {
  auto scene = decode(cdr);
  auto &objects = scene.world.collision_objects;
  auto values = rows.unchecked<2>();
  if (prefix.empty() || values.shape(1) != 10)
    throw std::invalid_argument("INVALID_MAP_ROWS");
  objects.reserve(objects.size() + values.shape(0));
  for (py::ssize_t i = 0; i < values.shape(0); ++i) {
    auto &obj = objects.emplace_back();
    obj.id = prefix + std::to_string(i);
    obj.header.frame_id = "world";
    obj.operation = Object::ADD;
    auto &shape = obj.primitives.emplace_back();
    shape.type = Primitive::BOX;
    shape.dimensions = {values(i, 7), values(i, 8), values(i, 9)};
    auto &pose = obj.primitive_poses.emplace_back();
    pose.position.x = values(i, 0);
    pose.position.y = values(i, 1);
    pose.position.z = values(i, 2);
    pose.orientation.x = values(i, 3);
    pose.orientation.y = values(i, 4);
    pose.orientation.z = values(i, 5);
    pose.orientation.w = values(i, 6);
  }
  return encode(scene);
}

// Decode the actual wire representation. Compare every other typed field
// against the independently constructed unloaded-map phase.
Matrix split(const std::string &cdr, const std::string &prefix, const std::string &reference) {
  auto scene = decode(cdr);
  auto &objects = scene.world.collision_objects;
  std::size_t first = 0;
  while (first < objects.size() && objects[first].id.rfind(prefix, 0) != 0)
    ++first;
  Matrix rows({static_cast<py::ssize_t>(objects.size() - first), py::ssize_t(10)});
  auto values = rows.mutable_unchecked<2>();
  for (std::size_t index = first; index < objects.size(); ++index) {
    const auto &obj = objects[index];
    const auto i = index - first;
    if (obj.id != prefix + std::to_string(i) || obj.header.frame_id != "world" ||
        obj.operation != Object::ADD || obj.pose != geometry_msgs::msg::Pose() ||
        obj.primitives.size() != 1 || obj.primitives[0].type != Primitive::BOX ||
        obj.primitives[0].dimensions.size() != 3 || obj.primitive_poses.size() != 1 ||
        !obj.meshes.empty() || !obj.planes.empty() || !obj.subframe_names.empty() ||
        !obj.mesh_poses.empty() || !obj.plane_poses.empty() || !obj.subframe_poses.empty())
      throw std::invalid_argument("INVALID_MAP_OBJECT");
    const auto &pose = obj.primitive_poses[0];
    values(i, 0) = pose.position.x;
    values(i, 1) = pose.position.y;
    values(i, 2) = pose.position.z;
    values(i, 3) = pose.orientation.x;
    values(i, 4) = pose.orientation.y;
    values(i, 5) = pose.orientation.z;
    values(i, 6) = pose.orientation.w;
    for (int j = 0; j < 3; ++j)
      values(i, j + 7) = obj.primitives[0].dimensions[j];
  }
  objects.resize(first);
  if (scene != decode(reference))
    throw std::invalid_argument("HELD_PHASE_OR_ENTITY_MISMATCH");
  return rows;
}
}  // namespace

PYBIND11_MODULE(held_map_cdr, module) {
  module.def("append", &append);
  module.def("split", &split);
}
