#include "uld_occ_observer/cargo_geometry.hpp"
#include <yaml-cpp/yaml.h>
#include <cmath>
#include <array>

namespace uld_occ_observer {
namespace {
std::vector<double> vector(const YAML::Node& row,std::size_t count) {
  if(!row.IsSequence()||row.size()!=count) throw Error("CARGO_GEOMETRY_VECTOR_REQUIRED");
  auto values=row.as<std::vector<double>>();
  for(double v:values) if(!std::isfinite(v)) throw Error("NONFINITE_CARGO_GEOMETRY");
  return values;
}
std::array<double,9> rotation(const YAML::Node& row) {
  auto q=vector(row,4); double norm=0; for(double v:q) norm+=v*v;
  if(std::abs(norm-1)>2e-9) throw Error("CARGO_GEOMETRY_UNIT_ROTATION_REQUIRED");
  const double x=q[0],y=q[1],z=q[2],w=q[3];
  return {1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w),2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w),
          2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)};
}
}
CargoGeometry cargo_geometry_from_json(const std::string& text) {
  if(text.empty()||text.size()>32768) throw Error("CARGO_GEOMETRY_RECORD_LIMIT");
  const auto root=YAML::Load(text); const auto g=root["geometry"];
  if(root["schema"].as<std::string>()!="placed-cargo-geometry-v1"||
     root["frame_id"].as<std::string>()!="container_link"||
     g["schema"].as<std::string>()!="canonical-cargo-geometry-v1") throw Error("CARGO_GEOMETRY_SCHEMA_MISMATCH");
  CargoGeometry result;
  result.object_id=g["object_id"].as<std::string>(); result.phase=g["phase"].as<std::string>();
  result.digest=g["digest"].as<std::string>(); result.previous_digest=g["previous_digest"].as<std::string>();
  YAML::Node measurement;
  for (const auto* key : {"measurement_id", "measurement_geometry_digest", "nominal_dimensions_wdh"})
    measurement[key] = g[key];
  result.measurement_identity=YAML::Dump(measurement);
  result.version=g["version"].as<std::uint64_t>(); result.record_json=text;
  if(result.object_id.empty()||result.object_id.size()>256||!result.version||result.digest.size()!=64||
     g["measurement_id"].as<std::string>().empty()||g["measurement_geometry_digest"].as<std::string>().empty())
    throw Error("CARGO_GEOMETRY_IDENTITY_REQUIRED");
  if(result.phase!="release_pending"&&result.phase!="placed_retained"&&result.phase!="settled")
    throw Error("CARGO_GEOMETRY_STATIC_PHASE_REQUIRED");
  if(result.phase=="settled"&&g["qualification_id"].as<std::string>().empty())
    throw Error("SETTLED_SPATIAL_QUALIFICATION_REQUIRED");
  auto dimensions=vector(g["collision_dimensions_wdh"],3);
  auto nominal_dimensions=vector(g["nominal_dimensions_wdh"],3);
  for(double v:dimensions) if(v<=0||v>20) throw Error("CARGO_GEOMETRY_DIMENSIONS_REQUIRED");
  for(double v:nominal_dimensions) if(v<=0||v>20) throw Error("CARGO_GEOMETRY_DIMENSIONS_REQUIRED");
  result.dimensions={dimensions[0],dimensions[1],dimensions[2]};
  const auto r=rotation(root["nominal_quaternion_xyzw"]), local=rotation(g["box_from_collision_quaternion_xyzw"]);
  auto p=vector(root["nominal_translation"],3), offset=vector(g["box_from_collision_translation"],3);
  for(int i=0;i<3;++i) for(int j=0;j<3;++j) {
    double v=0;for(int k=0;k<3;++k)v+=r[3*i+k]*local[3*k+j];
    result.container_from_collision.rotation[3*i+j]=v;
  }
  for(int i=0;i<3;++i) for(int j=0;j<3;++j) p[i]+=r[3*i+j]*offset[j];
  for(double v:p) if(std::abs(v)>100) throw Error("CARGO_GEOMETRY_COORDINATE_OUT_OF_RANGE");
  result.container_from_collision.translation={p[0],p[1],p[2]};
  return result;
}
}  // namespace uld_occ_observer
