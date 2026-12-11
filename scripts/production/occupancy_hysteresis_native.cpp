// Offline fixed-input harness. Classification and ray integration call the
// product OccupancyGrid; this file only seeds retained sensor state and exports
// arrays/counters for the ablation scorer. It grants no runtime authority.
#include "uld_occ_observer/occupancy_grid.hpp"
#include "uld_occ_observer/geometry.hpp"
#include <sstream>
#include <iomanip>
#include <cstring>

using namespace uld_occ_observer;
namespace {
struct Replay {
  UldDomain domain;
  OccupancyGrid grid;
  std::vector<float> odds;
  std::vector<unsigned char> states, sources;
  Replay(const GeometryDescriptor& descriptor,double res,OccupancyModelConfig model,
         const float* seed_odds,const unsigned char* seed_sources)
      :domain(descriptor,res),grid(res,64U*1024U*1024U,model) {
    const auto shape=domain.shape();const int n=shape.x*shape.y*shape.z;
    odds.assign(n,0);states.assign(n,0);sources.assign(n,0);
    if(!seed_odds)return;
    octomap::OcTree tree(res);
    for(int i=0;i<n;++i) {
      odds[i]=seed_odds[i];sources[i]=seed_sources[i];
      if(sources[i]==1 || (sources[i]==5 && odds[i]!=0.f)) {
        const CellIndex index{i%shape.x,i/shape.x%shape.y,i/(shape.x*shape.y)};
        tree.setNodeValue(key_from_cell_index(index),odds[i],true);
        states[i]=odds[i]>=0?2:1;
      }
    }
    tree.updateInnerOccupancy();
    std::ostringstream raw;tree.write(raw);auto bytes=raw.str();
    if(model.hysteresis_enabled()) {
      std::ostringstream wrapped;
      wrapped<<"uld-occ-hysteresis-v1\n"<<std::setprecision(17)<<model.free_threshold()
             <<" "<<model.occupancy_threshold<<" "<<bytes.size()<<" 0\n"<<bytes;
      bytes=wrapped.str();
    }
    grid=OccupancyGrid::fromCheckpointBytes(bytes,res,model);
  }
};
thread_local std::string last_error;
}
extern "C" const char* hys_error() {return last_error.c_str();}
extern "C" void* hys_new(const double* geometry_values,double resolution,double free_threshold,
                         const float* odds,const unsigned char* sources) {
  try {
    GeometryDescriptor d{"offline-fixed-input","offline-fixed-input",geometry_values[0],geometry_values[1],
                         geometry_values[2],geometry_values[3],{}};
    if(geometry_values[4]!=0)d.chamfer=Chamfer{geometry_values[5],geometry_values[6],geometry_values[7]};
    OccupancyModelConfig model;model.occupancy_free_threshold=free_threshold;
    return new Replay(d,resolution,model,odds,sources);
  } catch(const std::exception& e){last_error=e.what();return nullptr;}
}
extern "C" int hys_step(void* handle,const double* origin,const double* points,
                        const unsigned char* labels,int count,long long* counters) {
  try {
    auto& r=*static_cast<Replay*>(handle);std::vector<Vec3> endpoints;
    std::vector<std::uint8_t> structure;
    for(int i=0;i<count;++i) {endpoints.push_back({points[3*i],points[3*i+1],points[3*i+2]});structure.push_back(labels[i]);}
    OccupancyDiagnostic diagnostic(ProfileMode::Off);OccupancyScan scan;
    r.grid.collect(scan,{origin[0],origin[1],origin[2]},endpoints,r.domain,{false,&structure,0.0},diagnostic);
    auto mutations=r.grid.apply(scan,diagnostic);const auto s=r.domain.shape();
    counters[0]=scan.occupied_cells.size();counters[1]=scan.free_cells.size();counters[2]=0;
    for(const auto& m:mutations) {
      const int i=m.index.x+s.x*(m.index.y+s.y*m.index.z);
      if(m.existed && m.old_occupied!=m.occupied)++counters[2];
      r.odds[i]=m.new_log_odds;r.states[i]=m.occupied?2:1;
      if(r.sources[i]!=3)r.sources[i]=1;
    }
    return 0;
  } catch(const std::exception& e){last_error=e.what();return -1;}
}
extern "C" void hys_copy(void* handle,unsigned char* states,float* odds,unsigned char* sources) {
  auto& r=*static_cast<Replay*>(handle);
  std::memcpy(states,r.states.data(),r.states.size());
  std::memcpy(odds,r.odds.data(),r.odds.size()*sizeof(float));
  std::memcpy(sources,r.sources.data(),r.sources.size());
}
extern "C" void hys_delete(void* handle){delete static_cast<Replay*>(handle);}
