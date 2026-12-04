#include "uld_occ_observer/cargo_geometry.hpp"
#include <algorithm>
#include <cmath>

namespace uld_occ_observer {
void verify_cargo_shrink(const CargoGeometry& before, const CargoGeometry& after,
    const CargoShrinkProof& proof, const UldDomain& domain,
    const std::map<CellIndex,std::int64_t>& free_since) {
  const auto& r=before.container_from_collision.rotation;
  const auto& t=before.container_from_collision.translation;
  const auto& n=after.container_from_collision.translation;
  for(int i=0;i<9;++i) if(std::abs(r[i]-after.container_from_collision.rotation[i])>1e-12)
    throw Error("CARGO_SHRINK_ROTATION_CHANGED");
  const double old_half[]{before.dimensions.x/2,before.dimensions.y/2,before.dimensions.z/2};
  const double new_half[]{after.dimensions.x/2,after.dimensions.y/2,after.dimensions.z/2};
  const double delta[]{n.x-t.x,n.y-t.y,n.z-t.z};double low[3],high[3];
  for(int i=0;i<3;++i) {
    double offset=0;for(int j=0;j<3;++j) offset+=r[3*j+i]*delta[j];
    low[i]=offset-new_half[i];high[i]=offset+new_half[i];
    if(low[i]<-old_half[i]-1e-10||high[i]>old_half[i]+1e-10) throw Error("CARGO_SHRINK_NOT_SUBSET");
  }
  if(std::max({old_half[0]-new_half[0],old_half[1]-new_half[1],old_half[2]-new_half[2]})<=5e-9)
    throw Error("CARGO_SHRINK_REDUCTION_REQUIRED");
  const int erosion=std::ceil(.01/domain.resolution());
  if(erosion>64) throw Error("CARGO_PROOF_RESOURCE_LIMIT");
  // Independently validate every claimed eroded cell against receiver-owned
  // free transitions. No client-provided receipt or Boolean grants clearance.
  for(const auto& cell:proof.clear_cells) {
    for(int z=-erosion;z<=erosion;++z) for(int y=-erosion;y<=erosion;++y) for(int x=-erosion;x<=erosion;++x) {
      const CellIndex key{cell.x+x,cell.y+y,cell.z+z};
      const auto found=free_since.find(key);
      if(!domain.active(key)||found==free_since.end()||found->second<proof.settled_stamp_ns)
        throw Error("CARGO_OWNER_FREE_EVIDENCE_MISSING");
    }
  }
  const auto origin=domain.origin();const auto shape=domain.shape();const double res=domain.resolution();
  const double o[]{origin.x,origin.y,origin.z};const int count[]{shape.x,shape.y,shape.z};
  std::size_t visited=0;
  for(int axis=0;axis<3;++axis) for(int side=0;side<2;++side) {
    const double first=side?high[axis]:-old_half[axis],last=side?old_half[axis]:low[axis];
    if(last-first<=1e-10) continue;
    CargoGeometry slab=before;double dims[]{2*old_half[0],2*old_half[1],2*old_half[2]};dims[axis]=last-first;
    slab.dimensions={dims[0],dims[1],dims[2]};const double local=(first+last)/2;
    slab.container_from_collision.translation={t.x+r[axis]*local,t.y+r[3+axis]*local,t.z+r[6+axis]*local};
    const auto& p=slab.container_from_collision.translation;const double pos[]{p.x,p.y,p.z};int begin[3],end[3];
    for(int i=0;i<3;++i) {
      double extent=0;for(int j=0;j<3;++j)extent+=std::abs(r[3*i+j])*dims[j]/2;
      if(pos[i]-extent<o[i]-1e-10||pos[i]+extent>o[i]+count[i]*res+1e-10)
        throw Error("CARGO_REMOVED_SLAB_OUTSIDE_MAP");
      begin[i]=std::max(0,int(std::floor((pos[i]-extent-o[i])/res)));
      end[i]=std::min(count[i],int(std::ceil((pos[i]+extent-o[i])/res)));
    }
    for(int z=begin[2];z<end[2];++z)for(int y=begin[1];y<end[1];++y)for(int x=begin[0];x<end[0];++x) {
      if(++visited>1000000)throw Error("CARGO_PROOF_RESOURCE_LIMIT");
      const CellIndex key{x,y,z};
      if(cargo_overlaps_cell(domain.center(key),res/2,slab)&&!proof.clear_cells.count(key))
        throw Error("CARGO_REMOVED_SLAB_NOT_PROVEN_FREE");
    }
  }
}
}
