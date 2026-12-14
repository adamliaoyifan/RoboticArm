#pragma once
#include "luggage_decision_core/types.hpp"
#include <json/json.h>

namespace luggage_decision_core {
Pose read_pose(const Json::Value&);
Json::Value write_pose(const Pose&);
Vector3 read_vector3(const Json::Value&);
Joints read_joints(const Json::Value&);
Json::Value write_joints(const Joints&);
SceneGeometry read_geometry(const Json::Value&);
Box read_box(const Json::Value&);
VerticalPolicy read_vertical_policy(const Json::Value& request);
Json::Value write_placement(const Placement&);
Json::Value write_binding(const Binding&);
std::string read_file(const std::string&, std::size_t max_bytes=64*1024*1024);
}  // namespace luggage_decision_core
