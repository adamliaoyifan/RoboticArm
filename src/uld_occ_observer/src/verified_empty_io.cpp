#include "uld_occ_observer/verified_empty_io.hpp"

namespace uld_occ_observer {
namespace {
using TextField = std::pair<const char*, std::string VerifiedEmptyRegion::*>;
const TextField fields[] = {
  {"verification_id", &VerifiedEmptyRegion::verification_id},
  {"container_instance_id", &VerifiedEmptyRegion::container_instance_id},
  {"geometry_hash", &VerifiedEmptyRegion::geometry_hash},
  {"structure_model_sha256", &VerifiedEmptyRegion::structure_model_sha256},
  {"scene_revision", &VerifiedEmptyRegion::scene_revision},
  {"calibration_sha256", &VerifiedEmptyRegion::calibration_sha256},
  {"source_sha256", &VerifiedEmptyRegion::source_sha256},
  {"verified_by", &VerifiedEmptyRegion::verified_by},
  {"source_kind", &VerifiedEmptyRegion::source_kind},
  {"clock_domain", &VerifiedEmptyRegion::clock_domain}};
}
VerifiedEmptyRegion verification_from_yaml(const YAML::Node& node) {
  try {
    if (node["schema"].as<std::string>() != "verified_empty_region_v1" ||
        node["frame_id"].as<std::string>() != "container_link" || node["length_unit"].as<std::string>() != "m")
      throw Error("VERIFICATION_SCHEMA_MISMATCH");
    const std::set<std::string> allowed{"schema", "frame_id", "length_unit", "verification_id",
      "container_instance_id", "geometry_hash", "structure_model_sha256", "scene_revision",
      "calibration_sha256", "source_sha256", "verified_by", "source_kind", "clock_domain",
      "acquired_stamp_ns", "expires_stamp_ns", "uncertainty_m", "begin_container", "end_container"};
    if (!node.IsMap()) throw Error("INVALID_VERIFICATION_FORMAT");
    for (const auto& field : node)
      if (!allowed.count(field.first.as<std::string>())) throw Error("UNKNOWN_VERIFICATION_FIELD");
    VerifiedEmptyRegion r;
    for (const auto& field : fields) r.*field.second = node[field.first].as<std::string>();
    r.acquired_stamp_ns = node["acquired_stamp_ns"].as<std::int64_t>();
    r.expires_stamp_ns = node["expires_stamp_ns"].as<std::int64_t>();
    r.uncertainty_m = node["uncertainty_m"].as<double>();
    const auto a = node["begin_container"].as<std::vector<double>>();
    const auto b = node["end_container"].as<std::vector<double>>();
    if (a.size() != 3 || b.size() != 3) throw Error("INVALID_VERIFIED_REGION");
    r.begin_container = {a[0], a[1], a[2]}; r.end_container = {b[0], b[1], b[2]};
    return r;
  } catch (const YAML::Exception&) { throw Error("INVALID_VERIFICATION_FORMAT"); }
}
YAML::Node verification_to_yaml(const VerifiedEmptyRegion& r) {
  YAML::Node node;
  node["schema"] = "verified_empty_region_v1";
  node["frame_id"] = "container_link"; node["length_unit"] = "m";
  for (const auto& field : fields) node[field.first] = r.*field.second;
  node["acquired_stamp_ns"] = r.acquired_stamp_ns; node["expires_stamp_ns"] = r.expires_stamp_ns;
  node["uncertainty_m"] = r.uncertainty_m;
  for (auto v : {r.begin_container.x, r.begin_container.y, r.begin_container.z}) node["begin_container"].push_back(v);
  for (auto v : {r.end_container.x, r.end_container.y, r.end_container.z}) node["end_container"].push_back(v);
  return node;
}
}  // namespace uld_occ_observer
