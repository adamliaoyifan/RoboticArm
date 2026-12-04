#include "uld_occ_observer/observer.hpp"
#include <yaml-cpp/yaml.h>
#include <cmath>
#include <set>

namespace uld_occ_observer {
namespace {
void unique_keys(const YAML::Node& node) {
  if (node.IsMap()) {
    std::set<std::string> keys;
    for (const auto& item : node) {
      if (!keys.insert(item.first.as<std::string>()).second) throw Error("CARGO_DUPLICATE_FIELD");
      unique_keys(item.second);
    }
  } else if (node.IsSequence()) for (const auto& item : node) unique_keys(item);
}
bool same(const YAML::Node& a, const YAML::Node& b) {
  if (a.Type()!=b.Type() || a.size()!=b.size()) return false;
  if (a.IsScalar()) return a.Scalar()==b.Scalar();
  if (a.IsSequence()) {for(std::size_t i=0;i<a.size();++i) if(!same(a[i],b[i])) return false;}
  if (a.IsMap()) {for(const auto& item:a) {const auto other=b[item.first.as<std::string>()]; if(!other||!same(item.second,other))return false;}}
  return true;
}
}
CargoGeometry cargo_state_from_json(const std::string& text) {
  if(text.size()>131072) throw Error("CARGO_UPDATE_RESOURCE_LIMIT");
  const auto update=YAML::Load(text); unique_keys(update);
  if(update["schema"].as<std::string>()!="cargo-state-update-v2" || update.size()!=5)
    throw Error("CARGO_STATE_V2_REQUIRED");
  const auto state_text=update["state_json"].as<std::string>();
  const auto state=YAML::Load(state_text); unique_keys(state);
  const auto geometry_text=update["geometry_json"].as<std::string>();
  auto payload=YAML::Load(geometry_text); unique_keys(payload);
  const auto expected=update["state_digest"].as<std::string>();
  if(sha256(state_text)!=expected) throw Error("CARGO_STATE_DIGEST_MISMATCH");
  const auto geometry=state["geometry"];
  const auto digest=geometry["digest"].as<std::string>();
  if(sha256(geometry_text)!=digest) throw Error("CARGO_GEOMETRY_DIGEST_MISMATCH");
  payload["digest"]=digest;
  if(!same(payload,geometry)) throw Error("CARGO_GEOMETRY_PAYLOAD_MISMATCH");
  auto result=cargo_geometry_from_json(state_text);
  auto retained=YAML::Clone(geometry);
  for(const char* field:{"phase","version","previous_digest","digest"}) retained.remove(field);
  result.retained_identity=YAML::Dump(retained);
  YAML::Node nominal;
  nominal["translation"]=state["nominal_translation"];nominal["rotation"]=state["nominal_quaternion_xyzw"];
  result.nominal_identity=YAML::Dump(nominal);
  result.state_digest=expected;
  result.operation_id=update["operation_id"].as<std::string>();
  if(result.operation_id.size()!=64 || result.operation_id.find_first_not_of("0123456789abcdef")!=std::string::npos || result.object_id!="joint-operation-placed:"+result.operation_id)
    throw Error("CARGO_OPERATION_OWNER_MISMATCH");
  return result;
}
CargoShrinkProof cargo_shrink_proof_from_json(const std::string& text, const UldDomain& domain) {
  if(text.empty()||text.size()>16*1024*1024) throw Error("CARGO_OWNER_SHRINK_PROOF_REQUIRED");
  const auto p=YAML::Load(text); unique_keys(p);
  if(p["schema"].as<std::string>()!="settled-negative-space-proof-v1" ||
     p["spatial_basis"].as<std::string>()!="engineering_assumption")
    throw Error("CARGO_OWNER_SPATIAL_POLICY_UNSUPPORTED");
  const auto bounds=p["spatial_model"]["error_bound_xyz_m"].as<std::vector<double>>();
  // The receiver's supported engineering policy is fixed, never a caller-selected margin.
  if(bounds!=std::vector<double>{.01,.01,.01}) throw Error("CARGO_OWNER_SPATIAL_BOUND_MISMATCH");
  const auto origin=domain.origin();const auto shape=domain.shape();
  if(p["origin_container"].as<std::vector<double>>()!=std::vector<double>{origin.x,origin.y,origin.z} ||
     p["dimensions_xyz"].as<std::vector<int>>()!=std::vector<int>{shape.x,shape.y,shape.z} ||
     p["resolution_m"].as<double>()!=domain.resolution()) throw Error("CARGO_PROOF_GRID_MISMATCH");
  CargoShrinkProof result;result.settled_stamp_ns=p["settled_stamp_ns"].as<std::int64_t>();
  if(result.settled_stamp_ns<=0) throw Error("CARGO_SETTLED_STAMP_REQUIRED");
  const auto indices=p["qualified_clear_indices"];
  if(!indices.IsSequence()||indices.size()>1000000) throw Error("CARGO_PROOF_RESOURCE_LIMIT");
  for(const auto& item:indices) {
    const auto i=item.as<std::int64_t>();
    if(i<0||i>=std::int64_t(shape.x)*shape.y*shape.z) throw Error("CARGO_PROOF_GRID_MISMATCH");
    if(!result.clear_cells.insert({int(i%shape.x),int((i/shape.x)%shape.y),int(i/(shape.x*shape.y))}).second)
      throw Error("CARGO_DUPLICATE_PROOF_CELL");
  }
  return result;
}
}  // namespace uld_occ_observer
