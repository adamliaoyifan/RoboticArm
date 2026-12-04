#include "uld_occ_observer/observation_evidence.hpp"
#include "uld_occ_observer/observation_worker.hpp"
#include <filesystem>
#include <future>
#include <iostream>
#include <limits>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

using namespace uld_occ_observer;
int main() {
  int failures=0;
  const auto check=[&](bool ok,const char* label){if(!ok){++failures;std::cerr<<"FAIL "<<label<<'\n';}};
  const auto root=std::filesystem::temp_directory_path()/ ("observer-evidence-"+std::to_string(getpid()));
  std::filesystem::create_directory(root);
  GeometryDescriptor geometry{"geometry","artifact",1.,1.,0.,1.,{}};
  ObservationStore store(geometry,.02,{},"ros","config"), reference(geometry,.02,{},"ros","config");
  OpticalObservation input;
  input.identity={"optical","frame1","optical","ros","geometry",1,100};
  input.uld_from_optical.rotation={1,0,0,0,-1,0,0,0,-1};
  input.uld_from_optical.translation={0,0,.6}; input.uld_from_optical.stamp_ns=100;
  input.points_m={{.1,.1,.599},{.2,.1,.581},{.3,.1,.579},{.4,.1,.1},
                  {std::numeric_limits<double>::quiet_NaN(),0,.6}};
  auto expected=reference.integrate(input);
  check(expected.status=="INTEGRATED","synthetic floor/raised integration");
  const auto watched=store.domain()->index_of({.3,-.1,.021});
  store.set_evidence_cells({*watched});
  ObservationEvidence capture(root/"normal",store.domain(),{});
  std::promise<UpdateReceipt> done;
  {
    ObservationWorker worker(store,[&](const OpticalObservation& observed,const UpdateReceipt& receipt){
      // A real store read proves the callback is outside its mutation lock.
      check(store.snapshot()->identity().map_revision==receipt.identity.map_revision,"hook runs after committed integration");
      capture.record(observed,receipt);
    });
    check(worker.enqueue(input,[&](CompletedObservation result){done.set_value(result.receipt);}),"enqueue");
    auto future=done.get_future();
    check(future.wait_for(std::chrono::seconds(3))==std::future_status::ready,"worker completion");
  }
  capture.close(); capture.close();
  const auto rows=YAML::LoadAllFromFile((root/"normal/observations.yaml").string());
  check(rows.size()==1,"one accepted receipt");
  const auto hits=rows[0]["bottom_layer_endpoints"];
  check(hits.size()==2,"subvoxel floor endpoints retained; raised/invalid excluded");
  check(hits[0]["source_index"].as<int>()==0 && hits[1]["source_index"].as<int>()==1,"original source indices");
  check(std::abs(hits[0]["container_xyz"][2].as<double>()-.001)<1e-12,"raw millimetre height preserved");
  check(std::abs(hits[1]["container_xyz"][2].as<double>()-.019)<1e-12,"upper subvoxel height preserved");
  check(rows[0]["observation_sha256"].as<std::string>().size()==64,"whole observation bound");
  auto actual=store.snapshot(), baseline=reference.snapshot();
  check(actual->identity().map_revision==baseline->identity().map_revision,"same map revision");
  for(int x=0;x<50;++x)for(int y=0;y<50;++y)for(int z=0;z<50;++z){
    const auto a=actual->cell({x,y,z}),b=baseline->cell({x,y,z});
    if(a.known!=b.known || a.value.occupied!=b.value.occupied || a.value.log_odds!=b.value.log_odds){
      check(false,"capture changes no cells");x=y=z=50;
    }
  }
  const auto raised=store.domain()->index_of({.3,-.1,.021});
  check(raised && actual->cell(*raised).value.occupied,"raised obstacle stays occupied");
  ObservationEvidence limited(root/"limited",store.domain(),{},8);
  limited.record(input,expected);limited.close();
  auto summary=YAML::LoadFile((root/"limited/summary.yaml").string());
  check(!summary["complete"].as<bool>() && summary["error"].as<std::string>()=="BYTE_LIMIT","byte exhaustion explicit");
  check(summary["bytes"].as<unsigned>()==0,"cap preserves complete records only");
  ObservationEvidence lidar(root/"lidar",store.domain(),{});
  auto laser=input;laser.lidar_xyz=true;laser.points_m={{.1,.1,.599},{0,0,0}};laser.structure_terminal={1,0};
  lidar.record(laser,expected);lidar.close();
  auto laser_rows=YAML::LoadAllFromFile((root/"lidar/observations.yaml").string());
  check(laser_rows[0]["bottom_layer_endpoints"].size()==1 && laser_rows[0]["bottom_layer_endpoints"][0]["structure_terminal"].as<bool>(),"structure labels preserved; zero lidar discarded");
  summary=YAML::LoadFile((root/"normal/summary.yaml").string());
  check(summary["complete"].as<bool>() && summary["endpoints"].as<unsigned>()==2,"closed summary complete");
  // A separate watched-cell recorder binds committed hit/miss changes to the
  // actual input frame, while the all-cell comparison above proves no map change.
  ObservationStore watched_store(geometry,.02,{},"ros","config");
  watched_store.set_evidence_cells({*watched});
  const auto watched_receipt=watched_store.integrate(input);
  check(watched_receipt.evidence_mutations.size()==1,"only selected changed cell retained");
  check(watched_receipt.evidence_mutations.front().hit,"occupied update is a hit");
  check(!watched_receipt.evidence_mutations.front().existed,"first writer explicit");
  ObservationEvidence watched_capture(root/"watched",watched_store.domain(),{},1024*1024,{*watched});
  watched_capture.record(input,watched_receipt);watched_capture.close();
  auto watched_rows=YAML::LoadAllFromFile((root/"watched/observations.yaml").string());
  check(watched_rows[0]["committed_mutations"].size()==1,"committed mutation serialized");
  check(watched_rows[0]["watched_cell_endpoints"].size()==1,"non-floor endpoint retained");
  bool late_refused=false;
  try {watched_store.set_evidence_cells({*watched});}catch(const Error&){late_refused=true;}
  check(late_refused,"ROI cannot change after fusion starts");
  if(!failures)std::filesystem::remove_all(root);
  std::cout<<"observation-evidence failures="<<failures<<'\n';return failures?1:0;
}
