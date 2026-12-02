#include "uld_occ_observer/cargo_geometry.hpp"
#include "uld_occ_observer/block_storage.hpp"
#include <algorithm>
#include <cmath>
#include <map>

namespace uld_occ_observer {
bool cargo_overlaps_cell(const Vec3& center, double half, const CargoGeometry& object) {
  const auto& r = object.container_from_collision.rotation;
  const auto& p = object.container_from_collision.translation;
  const double delta[3]{p.x-center.x,p.y-center.y,p.z-center.z};
  const double b[3]{object.dimensions.x/2,object.dimensions.y/2,object.dimensions.z/2};
  // SAT for an axis-aligned cell and an oriented cargo box. Tiny arithmetic
  // padding is outward; it is not a configurable physical margin.
  double a[3][3];
  for (int i=0;i<3;++i) for(int j=0;j<3;++j) a[i][j]=std::abs(r[3*i+j])+1e-12;
  for(int i=0;i<3;++i)
    if(std::abs(delta[i])>half+b[0]*a[i][0]+b[1]*a[i][1]+b[2]*a[i][2]) return false;
  for(int j=0;j<3;++j) {
    double distance=0; for(int i=0;i<3;++i) distance+=delta[i]*r[3*i+j];
    if(std::abs(distance)>b[j]+half*(a[0][j]+a[1][j]+a[2][j])) return false;
  }
  for(int i=0;i<3;++i) for(int j=0;j<3;++j) {
    const int k=(i+1)%3,l=(i+2)%3,m=(j+1)%3,n=(j+2)%3;
    if(std::abs(delta[l]*r[3*k+j]-delta[k]*r[3*l+j])>
       half*(a[k][j]+a[l][j])+b[m]*a[i][n]+b[n]*a[i][m]) return false;
  }
  return true;
}
BlockRegistry compose_cargo_geometry(const UldDomain& domain, const BlockRegistry& input,
                                    const std::vector<CargoGeometry>& objects,
                                    std::vector<std::uint32_t>* sensor_free_indices) {
  if(objects.empty()) return input;
  auto output=input;
  const BlockLayout layout(domain.shape());
  std::map<CellIndex,std::shared_ptr<CellBlock>> changed;
  const auto origin=domain.origin(); const auto shape=domain.shape();
  const double resolution=domain.resolution(), half=resolution/2;
  for(const auto& object:objects) {
    const auto& r=object.container_from_collision.rotation;
    const auto& p=object.container_from_collision.translation;
    const double xyz[3]{p.x,p.y,p.z}, o[3]{origin.x,origin.y,origin.z};
    const double dims[3]{object.dimensions.x,object.dimensions.y,object.dimensions.z};
    const int shape_array[3]{shape.x,shape.y,shape.z}; int first[3],stop[3];
    for(int i=0;i<3;++i) {
      double extent=0; for(int j=0;j<3;++j) extent+=std::abs(r[3*i+j])*dims[j]/2;
      first[i]=std::max(0,static_cast<int>(std::floor((xyz[i]-extent-o[i])/resolution)));
      stop[i]=std::min(shape_array[i],static_cast<int>(std::ceil((xyz[i]+extent-o[i])/resolution)));
    }
    for(int z=first[2];z<stop[2];++z) for(int y=first[1];y<stop[1];++y) for(int x=first[0];x<stop[0];++x) {
      const CellIndex index{x,y,z}; if(!domain.active(index)) continue;
      const auto address=layout.locate(index); auto entry=output.find(address.block_index);
      if(entry==output.end()) continue; // Never turn unknown into a model observation.
      CellValue value; if(!entry->second->read(address.local_offset,value)||value.occupied) continue;
      if(!cargo_overlaps_cell(domain.center(index),half,object)) continue;
      auto it=changed.find(address.block_index);
      if(it==changed.end()) it=changed.emplace(address.block_index,std::make_shared<CellBlock>(*entry->second)).first;
      if(sensor_free_indices && !value.declared_free && !value.verified_empty && !value.structural)
        sensor_free_indices->push_back(x+shape.x*(y+shape.y*z));
      value.occupied=true; value.cargo_model=true; value.structural=false;
      value.declared_free=false; value.verified_empty=false;
      it->second->write(address.local_offset,value);
      output[address.block_index]=it->second;
    }
  }
  return output;
}
}  // namespace uld_occ_observer
