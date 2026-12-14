#include "luggage_decision_core/json_adapter.hpp"
#include <fstream>
#include <set>

namespace luggage_decision_core {
namespace {
double number(const Json::Value& value) {
  if (!value.isNumeric() || !std::isfinite(value.asDouble())) throw std::invalid_argument("FINITE_NUMBER_REQUIRED");
  return value.asDouble();
}
Bounds bounds(const Json::Value& value) {
  Bounds result{read_vector3(value["lower"]),read_vector3(value["upper"])};
  if ((result.lower.array()>result.upper.array()).any()) throw std::invalid_argument("REVERSED_BOUNDS");
  return result;
}
Json::Value vector3(const Vector3& value) {
  Json::Value result(Json::arrayValue);for (int i=0;i<3;++i) result.append(value[i]);return result;
}
}
Vector3 read_vector3(const Json::Value& value) {
  if (!value.isArray() || value.size()!=3) throw std::invalid_argument("VECTOR3_REQUIRED");
  return {number(value[0]),number(value[1]),number(value[2])};
}
Pose read_pose(const Json::Value& value) {
  Pose result=Pose::Identity();result.translation()=read_vector3(value["translation"]);
  const auto& q=value["quaternion_xyzw"];
  if (!q.isArray() || q.size()!=4) throw std::invalid_argument("QUATERNION_REQUIRED");
  Eigen::Quaterniond rotation(number(q[3]),number(q[0]),number(q[1]),number(q[2]));
  if (std::abs(rotation.squaredNorm()-1.)>1e-10) throw std::invalid_argument("UNIT_QUATERNION_REQUIRED");
  result.linear()=rotation.toRotationMatrix();require_pose(result);return result;
}
Json::Value write_pose(const Pose& pose) {
  Json::Value result;result["translation"]=vector3(pose.translation());
  Eigen::Quaterniond q(pose.linear());Json::Value rotation(Json::arrayValue);
  for (int i=0;i<4;++i) rotation.append(q.coeffs()[i]);
  result["quaternion_xyzw"]=rotation;return result;
}
Joints read_joints(const Json::Value& value) {
  if (!value.isArray() || value.size()!=6) throw std::invalid_argument("SIX_RAW_JOINTS_REQUIRED");
  Joints result;for (unsigned i=0;i<6;++i) result[i]=number(value[i]);return result;
}
Json::Value write_joints(const Joints& q) {
  Json::Value result(Json::arrayValue);for (double value : q) result.append(value);return result;
}
SceneGeometry read_geometry(const Json::Value& value) {
  SceneGeometry scene;scene.identity=value["identity"].asString();
  if (scene.identity.empty() || value["frame"].asString()!="container_absolute")
    throw std::invalid_argument("SCENE_FRAME_OR_IDENTITY");
  scene.hull=bounds(value["hull"]);scene.world_from_container=read_pose(value["world_from_container"]);
  if (value.isMember("opening_center_z")) scene.opening_center_z=number(value["opening_center_z"]);
  if (value.isMember("surface_pitch_m") || value.isMember("surface_origin_xy")) {
    scene.surface_pitch_m=number(value["surface_pitch_m"]);
    const auto& origin=value["surface_origin_xy"];
    if (scene.surface_pitch_m<=0. || !origin.isArray() || origin.size()!=2)
      throw std::invalid_argument("INVALID_SURFACE_GRID");
    scene.surface_origin_xy={number(origin[0]),number(origin[1])};
  }
  scene.min_support_ratio=number(value.get("min_support_ratio",1.));
  if (scene.min_support_ratio<=.5 || scene.min_support_ratio>1.)
    throw std::invalid_argument("INVALID_MIN_SUPPORT_RATIO");
  scene.hull_margin_m=number(value.get("hull_margin_m",0.));
  scene.top_clearance_m=number(value.get("top_clearance_m",0.));
  if(scene.hull_margin_m<0. || scene.top_clearance_m<0.)throw std::invalid_argument("NEGATIVE_PLACEMENT_MARGIN");
  for (const auto& plane : value["hull_planes"]) scene.hull_planes.emplace_back(read_vector3(plane["normal"]),number(plane["offset"]));
  for (const auto& patch : value["supports"]) scene.supports.push_back({bounds(patch),number(patch["z_container"]),
      patch["observed"].isBool() && patch["observed"].asBool(),patch["authority"].asString()});
  std::set<std::string> ids;
  for (const auto& placed : value["placed"]) {
    const auto id=placed["id"].asString();
    if (id.empty() || !ids.insert(id).second) throw std::invalid_argument("DUPLICATE_PLACED_BOX");
    PlacedBox item{id,bounds(placed),std::nullopt};
    if (placed.isMember("collision") || value.isMember("cargo_scene_sha256")) {
      const auto& record=placed["collision"];
      const auto digest=record["digest"].asString();
      if (!record["version"].isUInt64() || !record["version"].asUInt64() ||
          digest.size()!=64 || digest.find_first_not_of("0123456789abcdef")!=std::string::npos)
        throw std::invalid_argument("INVALID_CARGO_VERSION");
      item.collision=CollisionBox{read_pose(record["pose"]),read_vector3(record["dimensions"])};
      if ((item.collision->dimensions.array()<=0.).any())
        throw std::invalid_argument("INVALID_CARGO_DIMENSIONS");
    }
    scene.placed.push_back(std::move(item));
  }
  for (const auto& blocked : value["blocked"]) scene.blocked.push_back(bounds(blocked));
  return scene;
}
Box read_box(const Json::Value& value) {
  Box box;box.id=value["id"].asString();box.pickup_object_id=value.get("pickup_object_id",box.id).asString();
  if(box.pickup_object_id.empty())throw std::invalid_argument("PICKUP_OBJECT_ASSOCIATION_REQUIRED");
  box.dimensions_wdh=read_vector3(value["dimensions_wdh"]);
  box.world_from_pick_box=read_pose(value["world_from_pick_box"]);
  if (value.isMember("orientation_class") && value["orientation_class"]!="wdh" && value["orientation_class"]!="dwh")
    throw std::invalid_argument("UPWARD_FACE_MUST_BE_RETAINED");
  for (const auto& contact : value["contacts"]) {
    Contact parsed{read_vector3(contact["offset_box_m"]),read_pose(contact["box_from_tool"]),contact["observation_id"].asString()};
    if (contact.isMember("contact_point_tool_m")) parsed.contact_point_tool_m=read_vector3(contact["contact_point_tool_m"]);
    if (contact.isMember("collision_dimensions_wdh")) {
      parsed.collision_dimensions_wdh=read_vector3(contact["collision_dimensions_wdh"]);
      parsed.tool_from_collision_box=read_pose(contact["tool_from_collision_box"]);
    }
    box.contacts.push_back(std::move(parsed));
  }
  require_box(box);return box;
}
Json::Value write_placement(const Placement& p) {
  Json::Value value;value["box_id"]=p.box_id;value["container_from_box"]=write_pose(p.container_from_box);
  value["lower"]=vector3(p.envelope.lower);value["upper"]=vector3(p.envelope.upper);
  value["directed_yaw_deg"]=p.directed_yaw_deg;value["support_ratio"]=p.support_ratio;
  value["support_authority"]=p.support_authority;return value;
}
Json::Value write_binding(const Binding& b) {
  Json::Value result;result["placement"]=write_placement(b.placement);
  result["pick_contact_offset_box_m"]=vector3(b.contact.offset_box_m);
  result["contact_point_tool_m"]=vector3(b.contact.contact_point_tool_m);
  result["box_from_tool"]=write_pose(b.contact.box_from_tool);
  result["world_from_pick_tool"]=write_pose(b.world_from_pick_tool);
  result["world_from_release_tool"]=write_pose(b.world_from_release_tool);return result;
}
std::string read_file(const std::string& name, std::size_t cap) {
  std::ifstream file(name,std::ios::binary|std::ios::ate);
  if (!file || file.tellg()<0 || static_cast<std::size_t>(file.tellg())>cap) throw std::invalid_argument("INPUT_FILE_MISSING_OR_OVERSIZED");
  std::string raw(static_cast<std::size_t>(file.tellg()),'\0');file.seekg(0);file.read(raw.data(),raw.size());
  if (!file) throw std::invalid_argument("INPUT_FILE_READ_FAILED");return raw;
}
}  // namespace luggage_decision_core
