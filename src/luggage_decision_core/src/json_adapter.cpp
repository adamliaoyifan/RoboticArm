#include "luggage_decision_core/json_adapter.hpp"
#include <algorithm>
#include <fstream>
#include <map>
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
DirectionEvidence read_direction(const Json::Value& value) {
  DirectionEvidence result;
  result.kind=value["kind"].asString();
  bool known=false;
  for (const char* name : {"body_slope","wheel_ends"}) if (result.kind==name) {known=true;break;}
  if (!known) throw std::invalid_argument("UNSUPPORTED_MEASURED_DIRECTION_KIND");
  result.yaw_rad=number(value["yaw_rad"]);
  if (result.yaw_rad<=-pi || result.yaw_rad>pi) throw std::invalid_argument("DIRECTION_YAW_OUT_OF_RANGE");
  result.uncertainty_rad=number(value["uncertainty_rad"]);
  if (!(result.uncertainty_rad>=0.) || result.uncertainty_rad>=pi/2.)
    throw std::invalid_argument("DIRECTION_UNCERTAINTY_OUT_OF_RANGE");
  result.confidence=number(value["confidence"]);
  if (!(result.confidence>=0.) || result.confidence>1.) throw std::invalid_argument("DIRECTION_CONFIDENCE_OUT_OF_RANGE");
  return result;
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
  scene.support_policy=value.get("support_policy",native_support).asString();
  const bool continuous=scene.support_policy==continuous_support;
  if (continuous) {
    scene.elevation_evidence_digest=value["elevation_evidence_digest"].asString();
    const auto& digest=scene.elevation_evidence_digest;
    if (digest.size()!=64 || digest.find_first_not_of("0123456789abcdef")!=std::string::npos ||
        scene.surface_pitch_m<=0. || scene.min_support_ratio<.6)
      throw std::invalid_argument("VERIFIED_ELEVATION_REQUIRED");
    const auto& t=value["support_thresholds"];
    auto& limits=scene.support_thresholds;
    limits={number(t["max_predicted_settlement_m"]),number(t["contact_upper_epsilon_m"]),
            number(t["coplanarity_band_m"]),number(t["max_plane_rms_m"]),number(t["max_plane_tilt_rad"])};
    if (limits.max_predicted_settlement_m<0. || limits.contact_upper_epsilon_m<0. ||
        limits.coplanarity_band_m<0. || limits.max_plane_rms_m<0. ||
        limits.max_plane_tilt_rad<0. || limits.max_plane_tilt_rad>=pi/2.)
      throw std::invalid_argument("INVALID_SUPPORT_THRESHOLDS");
  } else if (scene.support_policy!=native_support || value.isMember("support_thresholds") ||
             value.isMember("elevation_evidence_digest")) {
    throw std::invalid_argument("INVALID_SUPPORT_POLICY");
  }
  std::map<int,std::pair<double,double>> spans;
  scene.hull_margin_m=number(value.get("hull_margin_m",0.));
  scene.top_clearance_m=number(value.get("top_clearance_m",0.));
  scene.eval_placement_inset_m=number(value.get("eval_placement_inset_m",0.));
  if(scene.hull_margin_m<0. || scene.top_clearance_m<0. || scene.eval_placement_inset_m<0.)
    throw std::invalid_argument("NEGATIVE_PLACEMENT_MARGIN");
  for (const auto& plane : value["hull_planes"]) scene.hull_planes.emplace_back(read_vector3(plane["normal"]),number(plane["offset"]));
  for (const auto& patch : value["supports"]) {
    SupportPatch support{bounds(patch),number(patch["z_container"]),
        patch["observed"].isBool() && patch["observed"].asBool(),patch["authority"].asString()};
    if (patch.isMember("measured_direction"))
      support.measured_direction=read_direction(patch["measured_direction"]);
    if (patch.isMember("non_bearing")) {
      if (!patch["non_bearing"].isBool() || !patch["non_bearing"].asBool() ||
          !support.observed || support.authority!=scene.identity ||
          support.z_container<=scene.hull.lower.z() || support.measured_direction ||
          support.bounds.lower.z()!=support.z_container || support.bounds.upper.z()!=support.z_container ||
          (support.bounds.upper-support.bounds.lower).head<2>().minCoeff()>scene.surface_pitch_m+1e-12)
        throw std::invalid_argument("INVALID_BEARING_EDGE");
      support.non_bearing=true;
    }
    if (patch.isMember("floor_only")) {
      if (!patch["floor_only"].isBool() || !patch["floor_only"].asBool() ||
          !support.observed || support.authority!=scene.identity ||
          support.z_container!=scene.hull.lower.z() ||
          support.bounds.lower.z()!=support.z_container || support.bounds.upper.z()!=support.z_container)
        throw std::invalid_argument("INVALID_FLOOR_SUPPORT");
      support.floor_only=true;
    }
    if (support.authority.rfind("hypothetical:",0)==0 || patch.isMember("predicted") || (!continuous && (patch.isMember("physical_z_container") ||
        patch.isMember("support_valid")))) throw std::invalid_argument("INVALID_SUPPORT_PROVENANCE");
    if (continuous) {
      const auto& b=support.bounds;
      const auto z=support.z_container;
      if (!support.observed || support.authority!=scene.identity || support.non_bearing ||
          b.lower.z()!=z || b.upper.z()!=z || z<scene.hull.lower.z() ||
          (b.lower.head<2>().array()>=b.upper.head<2>().array()).any())
        throw std::invalid_argument("INVALID_SUPPORT_FACE");
      if (z==scene.hull.lower.z()) {
        if (patch.isMember("support_valid") || patch.isMember("physical_z_container") ||
            support.measured_direction || patch.get("source",1).asInt()!=1)
          throw std::invalid_argument("INVALID_FLOOR_SUPPORT");
      } else if (!patch["support_valid"].isBool()) {
        throw std::invalid_argument("SUPPORT_VALID_REQUIRED");
      } else if (!patch["support_valid"].asBool()) {
        if (support.measured_direction || patch.isMember("physical_z_container"))
          throw std::invalid_argument("INVALID_SUPPORT_PROVENANCE");
        support.non_bearing=true;
      } else {
        if (!patch["source"].isInt() || patch["source"].asInt()!=1 ||
            patch["elevation_evidence_digest"].asString()!=scene.elevation_evidence_digest ||
            !patch["layer_id"].isInt() || patch["layer_id"].asInt()<=0)
          throw std::invalid_argument("INVALID_SUPPORT_PROVENANCE");
        const PhysicalSupport plane{number(patch["physical_z_container"]),number(patch["plane_rms_m"]),
            number(patch["mean_var_z_m2"]),number(patch["tilt_rad"]),number(patch["settlement_m"]),
            number(patch["max_settlement_m"]),patch["layer_id"].asInt(),patch["owner_id"].asString()};
        const auto& limits=scene.support_thresholds;
        if (plane.owner_id.empty() || plane.physical_z_container<=scene.hull.lower.z() ||
            plane.physical_z_container>scene.hull.upper.z() ||
            plane.plane_rms_m<0. || plane.plane_rms_m>limits.max_plane_rms_m ||
            plane.mean_var_z_m2<0. || plane.mean_var_z_m2>limits.max_plane_rms_m*limits.max_plane_rms_m ||
            plane.tilt_rad<0. || plane.tilt_rad>limits.max_plane_tilt_rad ||
            plane.max_settlement_m!=limits.max_predicted_settlement_m ||
            std::abs(plane.settlement_m-std::max(0.,z-plane.physical_z_container))>1e-12)
          throw std::invalid_argument("INVALID_PHYSICAL_SUPPORT");
        auto& span=spans.try_emplace(plane.layer_id,plane.physical_z_container,plane.physical_z_container).first->second;
        span.first=std::min(span.first,plane.physical_z_container);
        span.second=std::max(span.second,plane.physical_z_container);
        if (span.second-span.first>limits.coplanarity_band_m+1e-12)
          throw std::invalid_argument("NON_COPLANAR_SUPPORT_LAYER");
        support.physical=plane;
      }
    }
    scene.supports.push_back(support);
  }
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
  if (continuous) {
    for (const auto& patch : scene.supports) if (patch.physical) {
      const auto owner=std::find_if(scene.placed.begin(),scene.placed.end(),
          [&](const auto& item){return item.id==patch.physical->owner_id;});
      if (owner==scene.placed.end() ||
          std::abs(owner->bounds.upper.z()-patch.z_container)>.03 ||
          (owner->bounds.lower.head<2>().array()>patch.bounds.lower.head<2>().array()).any() ||
          (owner->bounds.upper.head<2>().array()<patch.bounds.upper.head<2>().array()).any())
        throw std::invalid_argument("INVALID_SUPPORT_OWNER");
    }
  }
  if (value.isMember("clearance_columns")) {
    const auto& columns=value["clearance_columns"];
    const auto digest=value["cargo_scene_sha256"].asString();
    if (!columns.isArray() || columns.empty() || scene.surface_pitch_m<=0. ||
        scene.min_support_ratio<.6 || scene.placed.empty() ||
        digest.size()!=64 || digest.find_first_not_of("0123456789abcdef")!=std::string::npos)
      throw std::invalid_argument("INVALID_CLEARANCE_SOURCE");
    const Vector3 origin(scene.surface_origin_xy.x(),scene.surface_origin_xy.y(),scene.hull.lower.z());
    auto aligned=[&](const Vector3& point) {
      const Vector3 index=(point-origin)/scene.surface_pitch_m;
      return index.allFinite() && (index.array()-index.array().round()).abs().maxCoeff()<1e-9;
    };
    std::size_t cells=0;
    const double pitch=scene.surface_pitch_m;
    for (const auto& column : columns) {
      const Bounds patch=bounds(column);
      if (column["authority"].asString()!=scene.identity ||
          !aligned(patch.lower) || !aligned(patch.upper) ||
          patch.lower.z()!=patch.upper.z() || patch.lower.z()<=origin.z() ||
          patch.upper.z()>=scene.hull.upper.z() ||
          (patch.lower.head<2>().array()>=patch.upper.head<2>().array()).any())
        throw std::invalid_argument("INVALID_CLEARANCE_COLUMN");
      const auto extent=((patch.upper-patch.lower)/pitch).eval();
      if (extent.x()*extent.y()>65536-cells || extent.x()<.5 || extent.y()<.5)
        throw std::invalid_argument("INVALID_CLEARANCE_EXTENT");
      for (int x=0;x<std::lround(extent.x());++x) for (int y=0;y<std::lround(extent.y());++y) {
        const Vector3 low=patch.lower+Vector3(x,y,-1.)*pitch;
        // Use the same closed projection boundary as CargoConstraints.sensor_states.
        Bounds cell{low.array()-2e-12,low.array()+pitch+2e-12};
        if (std::none_of(scene.placed.begin(),scene.placed.end(),
                         [&](const PlacedBox& box){return box.collision && box.overlaps(cell);}))
          throw std::invalid_argument("UNEXPLAINED_CLEARANCE_COLUMN");
        ++cells;
      }
      scene.clearance_columns.push_back(patch);
    }
  }
  for (const auto& blocked : value["blocked"]) {
    const auto b = bounds(blocked);
    if (blocked.isMember("state")) {
      const auto& state = blocked["state"];
      if (!state.isInt() || (state.asInt()!=0 && state.asInt()!=2) || scene.surface_pitch_m<=0.)
        throw std::invalid_argument("INVALID_BLOCKED_VOXEL_STATE");
      const auto kind = state.asInt()==2 ? BlockedVolume::Kind::occupied : BlockedVolume::Kind::unknown;
      const Vector3 origin(scene.surface_origin_xy.x(), scene.surface_origin_xy.y(), scene.hull.lower.z());
      scene.blocked.emplace_back(b,kind,origin,scene.surface_pitch_m);
    } else {
      scene.blocked.emplace_back(b.lower,b.upper);
    }
  }
  if (continuous) {
    // Disjointness is required for direct clipped sums. Clearance never
    // overlaps contact, even when the input has been edited for replay.
    std::vector<const Bounds*> sorted;
    for (const auto& p : scene.supports) sorted.push_back(&p.bounds);
    for (const auto& b : scene.clearance_columns) sorted.push_back(&b);
    std::sort(sorted.begin(),sorted.end(),[](auto a,auto b){return a->lower.x()<b->lower.x();});
    for (auto i=sorted.begin();i!=sorted.end();++i)
      for (auto j=std::next(i);j!=sorted.end() && (*j)->lower.x()<(*i)->upper.x();++j)
        if ((*i)->lower.y()<(*j)->upper.y() && (*i)->upper.y()>(*j)->lower.y())
          throw std::invalid_argument("OVERLAPPING_SUPPORT_FACES");
  }
  return scene;
}
Box read_box(const Json::Value& value) {
  Box box;box.id=value["id"].asString();box.pickup_object_id=value.get("pickup_object_id",box.id).asString();
  box.guarded_pickup_departure=value.get("guarded_pickup_departure",false).asBool();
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
    if (contact.isMember("lower_margin_m")) {
      parsed.lower_margin_m=number(contact["lower_margin_m"]);
      const Pose local=parsed.box_from_tool*parsed.tool_from_collision_box;
      const double growth=(parsed.collision_dimensions_wdh.z()-box.dimensions_wdh.z())/2.;
      if (parsed.lower_margin_m<0. || !local.linear().isApprox(Eigen::Matrix3d::Identity(),1e-8) ||
          std::abs(growth-local.translation().z()-parsed.lower_margin_m)>1e-8 ||
          growth+local.translation().z() < -1e-8)
        throw std::invalid_argument("PICKUP_SUPPORT_MARGIN_BINDING");
    }
    box.contacts.push_back(std::move(parsed));
  }
  if (value.isMember("bearing_direction"))
    box.bearing_direction=read_direction(value["bearing_direction"]);
  require_box(box);return box;
}
VerticalPolicy read_vertical_policy(const Json::Value& request) {
  VerticalPolicy policy;
  if (!request.isMember("vertical_policy")) {
    if (request.isMember("policy_digest")) throw std::invalid_argument("POLICY_DIGEST_WITHOUT_VERTICAL_POLICY");
    return policy;
  }
  const auto& value=request["vertical_policy"];
  if (!value.isObject()) throw std::invalid_argument("VERTICAL_POLICY_OBJECT_REQUIRED");
  static const char* allowed[]={"mode","guide_family","release_gap_candidates_m","profiles","max_combined_release_drop_m"};
  for (const auto& key : value.getMemberNames()) {
    bool known=false;
    for (const char* name : allowed) if (key==name) {known=true;break;}
    if (!known) throw std::invalid_argument("UNKNOWN_VERTICAL_POLICY_FIELD:"+key);
  }
  const auto& mode=value["mode"];
  if (!mode.isString() || mode.asString()!="adaptive")
    throw std::invalid_argument("UNSUPPORTED_VERTICAL_POLICY_MODE");
  policy.adaptive=true;
  policy.guide_family="adaptive";
  const auto& family=value["guide_family"];
  if (family && (!family.isString() || family.asString()!="adaptive"))
    throw std::invalid_argument("UNSUPPORTED_VERTICAL_GUIDE_FAMILY");
  const auto& digest=request["policy_digest"];
  if (!digest.isString() || digest.asString().size()!=64 ||
      digest.asString().find_first_not_of("0123456789abcdef")!=std::string::npos)
    throw std::invalid_argument("INVALID_POLICY_DIGEST");
  policy.digest=digest.asString();
  policy.max_combined_release_drop_m=number(value["max_combined_release_drop_m"]);
  if (*policy.max_combined_release_drop_m<=0.)
    throw std::invalid_argument("INVALID_COMBINED_RELEASE_DROP");
  const auto& gaps=value["release_gap_candidates_m"];
  if (!gaps.isArray() || gaps.empty() || gaps.size()>8)
    throw std::invalid_argument("RELEASE_GAP_CANDIDATES_REQUIRED_UPTO_8");
  std::set<double> unique;
  for (const auto& gap : gaps) {
    const double g=number(gap);
    if (g<=0. || g>.05) throw std::invalid_argument("RELEASE_GAP_OUT_OF_RANGE");
    if (!unique.insert(g).second) throw std::invalid_argument("DUPLICATE_RELEASE_GAP");
    policy.release_gap_candidates_m.push_back(g);
  }
  if (unique.size()<2) throw std::invalid_argument("MULTIPLE_RELEASE_GAPS_REQUIRED");
  const auto& profiles=value["profiles"];
  if (!profiles.isArray() || profiles.empty() || profiles.size()>16)
    throw std::invalid_argument("VERTICAL_PROFILES_REQUIRED_UPTO_16");
  for (const auto& profile : profiles) {
    if (!profile.isObject()) throw std::invalid_argument("VERTICAL_PROFILE_OBJECT_REQUIRED");
    static const char* profile_keys[]={"crossing_above_settled_m","entry_above_release_m","retreat_above_release_m"};
    for (const auto& key : profile.getMemberNames()) {
      bool known=false;
      for (const char* name : profile_keys) if (key==name) {known=true;break;}
      if (!known) throw std::invalid_argument("UNKNOWN_VERTICAL_PROFILE_FIELD:"+key);
    }
    RequestedVerticalProfile item;
    item.crossing_above_settled_m=number(profile["crossing_above_settled_m"]);
    item.entry_above_release_m=number(profile["entry_above_release_m"]);
    item.retreat_above_release_m=number(profile["retreat_above_release_m"]);
    if (item.crossing_above_settled_m<=0.) throw std::invalid_argument("CROSSING_ABOVE_SETTLED_POSITIVE_REQUIRED");
    if (item.entry_above_release_m<.02-1e-12 || item.retreat_above_release_m<.02-1e-12)
      throw std::invalid_argument("ENTRY_RETREAT_BELOW_20MM");
    policy.profiles.push_back(item);
  }
  return policy;
}
Json::Value write_placement(const Placement& p) {
  Json::Value value;value["box_id"]=p.box_id;value["container_from_box"]=write_pose(p.container_from_box);
  value["lower"]=vector3(p.envelope.lower);value["upper"]=vector3(p.envelope.upper);
  value["directed_yaw_deg"]=p.directed_yaw_deg;value["support_ratio"]=p.support_ratio;
  value["support_authority"]=p.support_authority;
  if (p.layer_id>=0) {
    value["layer_id"]=p.layer_id;
    for (double drop : p.predicted_settlement_interval_m)
      value["predicted_settlement_interval_m"].append(drop);
    value["support_policy"]=continuous_support;
    value["elevation_evidence_digest"]=p.elevation_evidence_digest;
  }
  if (!p.admissible_gaps_m.empty()) {
    value["admissible_gaps_m"]=Json::Value(Json::arrayValue);
    for (double gap : p.admissible_gaps_m) value["admissible_gaps_m"].append(gap);
  }
  if (p.stack_alternated) value["stack_alternated"]=true;
  return value;
}
Json::Value write_binding(const Binding& b) {
  Json::Value result;result["placement"]=write_placement(b.placement);
  result["pick_contact_offset_box_m"]=vector3(b.contact.offset_box_m);
  result["contact_point_tool_m"]=vector3(b.contact.contact_point_tool_m);
  result["box_from_tool"]=write_pose(b.contact.box_from_tool);
  result["world_from_pick_tool"]=write_pose(b.world_from_pick_tool);
  result["world_from_release_tool"]=write_pose(b.world_from_release_tool);
  if (b.release_gap_m!=.05) result["release_gap_m"]=b.release_gap_m;
  return result;
}
std::string read_file(const std::string& name, std::size_t cap) {
  std::ifstream file(name,std::ios::binary|std::ios::ate);
  if (!file || file.tellg()<0 || static_cast<std::size_t>(file.tellg())>cap) throw std::invalid_argument("INPUT_FILE_MISSING_OR_OVERSIZED");
  std::string raw(static_cast<std::size_t>(file.tellg()),'\0');file.seekg(0);file.read(raw.data(),raw.size());
  if (!file) throw std::invalid_argument("INPUT_FILE_READ_FAILED");return raw;
}
}  // namespace luggage_decision_core
