#include "uld_occ_observer/configuration.hpp"
#include "uld_occ_observer/checkpoint_io.hpp"
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

using namespace uld_occ_observer;
namespace {
void require(bool value, const char* message) { if (!value) throw Error(message); }
GeometryDescriptor geometry() { return {"geometry", "artifact", 1., 1., 0., 1., {}}; }
constexpr CellIndex target{5,5,5};
const Vec3 origin{-.45,.05,.55}, hit{.05,.05,.55}, miss{.35,.05,.55};

std::vector<OccupancyMutation> update(OccupancyGrid& grid, bool occupied) {
  UldDomain domain(geometry(),.1);
  OccupancyDiagnostic diagnostic(ProfileMode::Off);
  OccupancyScan scan;
  grid.collect(scan,origin,{occupied?hit:miss},domain,{},diagnostic);
  return grid.apply(scan,diagnostic);
}
OpticalObservation observation(int sequence, bool occupied, std::uint64_t epoch=1) {
  OpticalObservation input;
  input.identity={"livox",std::to_string(sequence),"livox_frame","ros","geometry",epoch,sequence};
  input.lidar_xyz=true;
  input.uld_from_optical.translation=origin; input.uld_from_optical.stamp_ns=sequence;
  auto p=occupied?hit:miss;
  input.points_m={{p.x-origin.x,p.y-origin.y,p.z-origin.z}};
  return input;
}

void baseline_equivalence() {
  OccupancyModelConfig explicit_off; explicit_off.occupancy_free_threshold=.5;
  OccupancyGrid implicit(.1), explicit_grid(.1,64U*1024U*1024U,explicit_off);
  for (int n=0;n<120;++n) {
    auto a=update(implicit,n%7<3),b=update(explicit_grid,n%7<3);
    require(a.size()==b.size(),"M0 mutation count");
    for(std::size_t i=0;i<a.size();++i)
      require(a[i].index==b[i].index && a[i].old_log_odds==b[i].old_log_odds &&
              a[i].new_log_odds==b[i].new_log_odds && a[i].occupied==b[i].occupied &&
              a[i].old_occupied==b[i].old_occupied,"M0 mutation bytes");
    require(implicit.serialize()==explicit_grid.serialize(),"M0 checkpoint bytes");
    auto restored=OccupancyGrid::fromCheckpointBytes(implicit.serialize(),.1,explicit_off);
    require(restored.occupied(target)==implicit.occupied(target),"M0 restore");
  }
}

void transitions_and_checkpoint(double threshold, const std::filesystem::path& root) {
  OccupancyModelConfig model; model.occupancy_free_threshold=threshold;
  OccupancyGrid grid(.1,64U*1024U*1024U,model);
  update(grid,false);require(!grid.occupied(target),"UNKNOWN to FREE");
  update(grid,true);require(grid.occupied(target),"FREE to OCCUPIED");
  update(grid,false); update(grid,false);
  require(grid.occupied(target),"occupied band resists misses");
  const auto saved=grid.serialize();
  auto restored=OccupancyGrid::fromCheckpointBytes(saved,.1,model);
  require(restored.occupied(target),"checkpoint retains band classification");
  require(restored.serialize()==saved,"checkpoint deterministic bytes");
  bool refused=false;
  try { auto invalid=OccupancyGrid::fromCheckpointBytes(saved,.1); (void)invalid; }
  catch(const Error&) { refused=true; }
  require(refused,"wrong checkpoint policy refuses");
  OccupancyGrid plain(.1);update(plain,true);
  refused=false;
  try { auto invalid=OccupancyGrid::fromCheckpointBytes(plain.serialize(),.1,model); (void)invalid; }
  catch(const Error&) { refused=true; }
  require(refused,"ambiguous old checkpoint refuses under enabled hysteresis");
  for(int n=0;n<15;++n) { update(grid,false);update(restored,false); }
  require(!grid.occupied(target) && !restored.occupied(target),"ordinary occupied clears");
  grid.reset();update(grid,true);require(grid.occupied(target),"UNKNOWN to OCCUPIED");
  for(int n=0;n<30;++n)update(grid,true);
  int frames=0;
  while(grid.occupied(target) && frames<16) { update(grid,false);++frames; }
  require(!grid.occupied(target) && frames<=15,"saturated cell cannot lock");
  std::cout<<"free_threshold="<<threshold<<" saturated_clear_frames="<<frames<<'\n';

  ObservationStore store(geometry(),.1,{},"ros","config",false,{},0.,0.,model);
  require(store.integrate(observation(1,true)).status=="INTEGRATED","Store first hit");
  for(int n=2;n<=4;++n) require(store.integrate(observation(n,false)).status=="INTEGRATED","Store miss");
  const auto cell=store.snapshot()->cell(target);
  require(cell.known && cell.value.occupied && cell.value.log_odds<0,"Block keeps occupied band");
  const auto path=(root/("checkpoint-"+std::to_string(threshold)+".yaml")).string();
  write_checkpoint(store.checkpoint(),path);
  ObservationStore other(geometry(),.1,{},"ros","config",false,{},0.,0.,model);
  require(other.restore(read_checkpoint(path),1)==2,"Store checkpoint epoch");
  const auto restored_cell=other.snapshot()->cell(target);
  require(restored_cell.value.occupied && restored_cell.value.log_odds==cell.value.log_odds,
          "Store/Block checkpoint state and probability");
  for(int n=5;n<=19;++n) {
    require(store.integrate(observation(n,false)).status=="INTEGRATED","Store continued miss");
    require(other.integrate(observation(n,false,2)).status=="INTEGRATED","restored continued miss");
    const auto a=store.snapshot()->cell(target),b=other.snapshot()->cell(target);
    require(a.value.occupied==b.value.occupied && a.value.log_odds==b.value.log_odds,"restore continuation exact");
  }
  require(!other.snapshot()->cell(target).value.occupied,"restored Store clears");
}

void config_identity(const std::filesystem::path& root) {
  const std::string descriptor=R"({"schema_version":1,"frame_id":"container_link","geometry_hash":"geometry","length":1.0,"width":1.0,"floor_z":0.0,"ceiling_z":1.0})";
  YAML::Node envelope;envelope["schema"]="uld_geometry_export_v1";
  envelope["descriptor_json"]=descriptor;envelope["descriptor_sha256"]=sha256(descriptor);
  const auto geometry_path=(root/"geometry.yaml").string();
  const auto config_path=(root/"observer.yaml").string();
  {std::ofstream out(geometry_path);out<<envelope;}
  const std::string baseline="resolution_m: 0.1\ndepth_z_min_m: 0.52\ndepth_z_max_m: 6.0\nclock_domain: ros\n";
  {std::ofstream out(config_path);out<<baseline;}
  auto original=load_configuration(geometry_path,config_path);
  {std::ofstream out(config_path);out<<baseline<<"occupancy_free_threshold: 0.5\n";}
  auto disabled=load_configuration(geometry_path,config_path);
  require(disabled.digest==original.digest && disabled.model.is_default(),"disabled config byte identity");
  {std::ofstream out(config_path);out<<baseline<<"occupancy_free_threshold: 0.3\n";}
  auto enabled=load_configuration(geometry_path,config_path);
  require(enabled.digest!=original.digest && enabled.model.hysteresis_enabled(),"enabled config bound");
  for(double invalid : {0.,.1,.51}) {
    OccupancyModelConfig model;model.occupancy_free_threshold=invalid;
    bool refused=false;try {model.validate();}catch(const Error&){refused=true;}
    require(refused,"invalid or unreachable free threshold refused");
  }
}
}
int main() {
  try {
    const auto root=std::filesystem::temp_directory_path()/("occ-hysteresis-"+std::to_string(getpid()));
    std::filesystem::create_directories(root);
    baseline_equivalence();config_identity(root);
    for(double threshold : {.3,.25,.2})transitions_and_checkpoint(threshold,root);
    std::cout<<"hysteresis behavior, identity and checkpoint PASS\n";
    return 0;
  } catch(const std::exception& error) {std::cerr<<error.what()<<'\n';return 1;}
}
