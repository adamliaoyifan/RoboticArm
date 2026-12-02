#include "uld_occ_observer/observer.hpp"
#include <functional>
#include <algorithm>
#include <iostream>
using namespace uld_occ_observer;
int main() {
  int failures=0, checks=0;
  auto check=[&](bool ok,const char* name){++checks;if(!ok){++failures;std::cerr<<"FAIL "<<name<<'\n';}};
  auto refuses=[&](const std::function<void()>& fn,const std::string& reason){
    try{fn();check(false,reason.c_str());}catch(const Error& e){check(e.what()==reason,e.what());}};
  GeometryDescriptor descriptor{"geometry","artifact",1.,1.,0.,1.,{}};
  ObservationStore store(descriptor,.1,{},"ros","config");
  CargoGeometry box; box.object_id="cargo1";box.phase="release_pending";box.version=2;
  box.previous_digest=std::string(64,'d');box.digest=std::string(64,'a');box.record_json="pending-fixture";box.measurement_identity="measured1";
  box.dimensions={.2,.2,.2};box.container_from_collision.translation={.05,-.05,.45};
  refuses([&]{store.apply_cargo_geometry(1,box,"","release");},"CARGO_REQUIRES_OBSERVED_SESSION");
  OpticalObservation ray;ray.identity={"lidar","one","lidar","ros","geometry",1,100};
  ray.lidar_xyz=true;ray.uld_from_optical.translation={-.45,-.05,.45};
  ray.uld_from_optical.stamp_ns=100;ray.points_m={{.9,0.,0.}};
  check(store.integrate(ray).status=="INTEGRATED","actual sensor evidence");
  auto before=store.snapshot(); const auto before_surface=before->surface();
  check(before->cell({5,4,4}).known&&!before->cell({5,4,4}).value.occupied,"old free control");
  const auto checkpoint=store.checkpoint();
  auto applied=store.apply_cargo_geometry(1,box,"","release");auto after=store.snapshot();
  check(applied.map_revision==before->identity().map_revision+1,"map publication advances once");
  check(applied.observed_revision==before->identity().observed_revision,"no forged sensor revision");
  check(after->cell({5,4,4}).value.cargo_model&&after->cell({5,4,4}).value.occupied,"old free blocked");
  check(!after->cell({5,5,4}).known,"unknown not promoted");
  check(after->cell({9,4,4}).value.occupied&&!after->cell({9,4,4}).value.cargo_model,"sensor hit remains sensor");
  check(before->cell({5,4,4}).known&&!before->cell({5,4,4}).value.occupied,"pinned previous snapshot immutable");
  check(!after->surface()->at(45).has_occupied,"model does not invent observed support");
  const auto& raw_free=after->cargo_sensor_free_indices();
  check(std::find(raw_free.begin(),raw_free.end(),445)!=raw_free.end(),"raw sensor provenance retained below projection");
  check(after->cargo_geometry_records()==std::vector<std::string>{"pending-fixture"},"same lease object record");
  check(store.apply_cargo_geometry(1,box,"","release").map_revision==applied.map_revision,"idempotent event");
  auto wrong=box;wrong.record_json="changed";
  refuses([&]{store.apply_cargo_geometry(1,wrong,"","release");},"CARGO_EVENT_REPLAY_CONFLICT");
  refuses([&]{store.apply_cargo_geometry(2,box,"","new");},"EPOCH_MISMATCH");
  refuses([&]{store.checkpoint();},"CARGO_GEOMETRY_CHECKPOINT_UNSUPPORTED");
  refuses([&]{store.restore(checkpoint,1);},"CARGO_GEOMETRY_RESTORE_ACTIVE_OBJECTS");
  auto retained=box;retained.phase="placed_retained";retained.previous_digest=box.digest;
  retained.digest=std::string(64,'b');retained.version=3;retained.record_json="retained-fixture";
  wrong=retained;wrong.dimensions.x=.1;
  refuses([&]{store.apply_cargo_geometry(1,wrong,box.digest,"retain");},"UNQUALIFIED_CARGO_GEOMETRY_CHANGE");
  wrong=retained;wrong.measurement_identity="different";
  refuses([&]{store.apply_cargo_geometry(1,wrong,box.digest,"retain");},"CARGO_MEASUREMENT_IDENTITY_MISMATCH");
  check(store.snapshot()->identity().map_revision==applied.map_revision,"rejected transactions atomic");
  check(store.apply_cargo_geometry(1,retained,box.digest,"retain").map_revision==applied.map_revision+1,"retain publishes new version");
  refuses([&]{store.apply_cargo_geometry(1,box,"","release");},"CARGO_EVENT_SUPERSEDED");
  ray.identity.observation_id="two";ray.identity.stamp_ns=200;ray.uld_from_optical.stamp_ns=200;
  check(store.integrate(ray).status=="INTEGRATED","later miss integrates normally");
  check(store.snapshot()->cell({5,4,4}).value.cargo_model,"later ray cannot remove object authority");
  auto settled=retained;settled.phase="settled";settled.version=4;settled.previous_digest=retained.digest;
  settled.digest=std::string(64,'c');settled.record_json="qualified-settled-fixture";settled.dimensions.x=.1;
  const auto current_revision=store.snapshot()->identity().map_revision;
  refuses([&]{store.apply_cargo_geometry(1,settled,retained.digest,"settle",current_revision-1);},
      "SETTLED_PROOF_MAP_REVISION_CHANGED");
  check(store.apply_cargo_geometry(1,settled,retained.digest,"settle",current_revision).map_revision==current_revision+1,
      "settled publication is bound to exact proof revision");
  refuses([&]{store.reset(1);},"CARGO_ACTIVE_RESET_REFUSED");
  refuses([&]{store.initialize_empty(1,"late","operator",300);},"INITIALIZATION_REQUIRES_UNUSED_MAP");
  check(store.snapshot()->cargo_geometry_records()==std::vector<std::string>{"qualified-settled-fixture"},"lifecycle refusal preserves cargo");
  std::cout<<checks<<" controls, "<<failures<<" failed\n";return failures?1:0;
}
