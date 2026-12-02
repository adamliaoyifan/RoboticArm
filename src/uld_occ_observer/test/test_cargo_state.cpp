#include "uld_occ_observer/observer.hpp"
#include <yaml-cpp/yaml.h>
#include <iostream>
#include <functional>
using namespace uld_occ_observer;
int main() {
  int checks=0,failures=0;
  auto check=[&](bool good,const char* name){++checks;if(!good){++failures;std::cerr<<name<<'\n';}};
  auto refuses=[&](auto action,const std::string& reason){try{action();check(false,reason.c_str());}catch(const Error& e){check(e.what()==reason,e.what());}};
  const std::string op(64,'a');
  const std::string geometry=R"({"schema":"canonical-cargo-geometry-v1","object_id":"joint-operation-placed:)"+op+R"(","measurement_id":"m1","measurement_geometry_digest":")"+std::string(64,'b')+R"(","phase":"release_pending","version":2,"previous_digest":")"+std::string(64,'c')+R"(","nominal_dimensions_wdh":[0.2,0.2,0.2],"collision_dimensions_wdh":[0.2,0.2,0.2],"box_from_collision_translation":[0.0,0.0,0.0],"box_from_collision_quaternion_xyzw":[0.0,0.0,0.0,1.0],"qualification_id":"","uncertainty_sources":[]})";
  auto g=YAML::Load(geometry);g["digest"]=sha256(geometry);
  YAML::Node record;record["schema"]="placed-cargo-geometry-v1";record["geometry"]=g;
  record["frame_id"]="container_link";
  record["nominal_translation"]=std::vector<double>{0.,0.,.5};
  record["nominal_quaternion_xyzw"]=std::vector<double>{0.,0.,0.,1.};
  const auto state=YAML::Dump(record);
  YAML::Node wire;wire["schema"]="cargo-state-update-v2";wire["operation_id"]=op;
  wire["state_json"]=state;wire["state_digest"]=sha256(state);wire["geometry_json"]=geometry;
  const auto valid=cargo_state_from_json(YAML::Dump(wire));
  check(valid.state_digest==sha256(state),"complete state accepted");
  auto bad=YAML::Clone(wire);bad["state_digest"]=std::string(64,'f');
  refuses([&]{cargo_state_from_json(YAML::Dump(bad));},"CARGO_STATE_DIGEST_MISMATCH");
  bad=YAML::Clone(wire);bad["geometry_json"]=geometry+" ";
  refuses([&]{cargo_state_from_json(YAML::Dump(bad));},"CARGO_GEOMETRY_DIGEST_MISMATCH");
  bad=YAML::Clone(wire);bad["operation_id"]=std::string(64,'d');
  refuses([&]{cargo_state_from_json(YAML::Dump(bad));},"CARGO_OPERATION_OWNER_MISMATCH");
  const GeometryDescriptor descriptor{"geometry","artifact",1.,1.,0.,1.,{}};
  UldDomain domain(descriptor,.1);
  CargoGeometry before=valid,after=valid;before.dimensions={.4,.4,.4};after.dimensions={.2,.2,.2};
  CargoShrinkProof proof;proof.settled_stamp_ns=100;
  std::map<CellIndex,std::int64_t> free_since;
  for(int z=0;z<10;++z)for(int y=0;y<10;++y)for(int x=0;x<10;++x)free_since[{x,y,z}]=200;
  for(int z=1;z<9;++z)for(int y=1;y<9;++y)for(int x=1;x<9;++x)proof.clear_cells.insert({x,y,z});
  try{verify_cargo_shrink(before,after,proof,domain,free_since);check(true,"owner proof accepted");}
  catch(const Error& e){check(false,e.what());}
  auto missing=free_since;missing.erase({4,4,4});
  refuses([&]{verify_cargo_shrink(before,after,proof,domain,missing);},"CARGO_OWNER_FREE_EVIDENCE_MISSING");
  missing=free_since;missing[{4,4,4}]=50;
  refuses([&]{verify_cargo_shrink(before,after,proof,domain,missing);},"CARGO_OWNER_FREE_EVIDENCE_MISSING");
  auto enlarged=after;enlarged.dimensions.x=.6;
  refuses([&]{verify_cargo_shrink(before,enlarged,proof,domain,free_since);},"CARGO_SHRINK_NOT_SUBSET");
  auto empty=proof;empty.clear_cells.clear();
  refuses([&]{verify_cargo_shrink(before,after,empty,domain,free_since);},"CARGO_REMOVED_SLAB_NOT_PROVEN_FREE");
  ObservationStore store(descriptor,.1,{},"ros","config");
  OpticalObservation ray;ray.identity={"sensor","one","sensor","ros","geometry",1,100};
  ray.lidar_xyz=true;ray.uld_from_optical.stamp_ns=100;ray.uld_from_optical.translation={-.45,0.,.5};ray.points_m={{.9,0.,0.}};
  check(store.integrate(ray).status=="INTEGRATED","real integration");
  refuses([&]{store.initialize_empty(1,"late","operator",200);},"INITIALIZATION_REQUIRES_UNUSED_MAP");
  const auto applied=store.apply_cargo_geometry(1,valid,"",op+":release_pending");
  check(store.apply_cargo_geometry(1,valid,"",op+":release_pending").map_revision==applied.map_revision,"idempotent full state");
  auto pose_changed=valid;pose_changed.state_digest=std::string(64,'e');pose_changed.record_json+=" ";
  refuses([&]{store.apply_cargo_geometry(1,pose_changed,"",op+":release_pending");},"CARGO_EVENT_REPLAY_CONFLICT");
  auto retained=valid;retained.phase="placed_retained";retained.version=3;
  retained.previous_digest=valid.digest;retained.digest=std::string(64,'d');
  retained.state_digest=std::string(64,'f');retained.record_json="retained-v2-fixture";
  refuses([&]{store.apply_cargo_geometry(1,retained,valid.digest,op+":placed_retained");},"CARGO_GEOMETRY_VERSION_MISMATCH");
  auto changed=retained;changed.nominal_identity="another-pose";
  refuses([&]{store.apply_cargo_geometry(1,changed,valid.state_digest,op+":placed_retained");},"UNQUALIFIED_CARGO_STATE_CHANGE");
  changed=retained;changed.measurement_identity="another-measurement";
  refuses([&]{store.apply_cargo_geometry(1,changed,valid.state_digest,op+":placed_retained");},"CARGO_MEASUREMENT_IDENTITY_MISMATCH");
  check(store.apply_cargo_geometry(1,retained,valid.state_digest,op+":placed_retained").map_revision==applied.map_revision+1,"complete-state CAS commits once");
  auto settled=retained;settled.phase="settled";settled.version=4;settled.previous_digest=retained.digest;
  settled.digest=std::string(64,'e');settled.state_digest=std::string(64,'c');settled.record_json="settled-v2-fixture";
  refuses([&]{store.apply_cargo_geometry(1,settled,retained.state_digest,op+":settled",applied.map_revision+1);},"CARGO_OWNER_SHRINK_PROOF_REQUIRED");
  check(store.snapshot()->identity().observed_revision==1,"model writes do not invent observations");
  refuses([&]{store.reset(1);},"CARGO_ACTIVE_RESET_REFUSED");
  std::cout<<checks<<" controls, "<<failures<<" failed\n";
  return failures?1:0;
}
