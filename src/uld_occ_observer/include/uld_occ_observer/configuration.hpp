#pragma once
#include "uld_occ_observer/observer.hpp"
#include <optional>

namespace uld_occ_observer {
// File IO is separate from the ROS-free algorithm and state owner.
struct ObserverConfiguration {
  GeometryDescriptor geometry;
  DepthZConfig depth;
  double resolution{.01};
  bool discretize_endpoints{false};
  double free_ray_pullback_m{0.0};
  OccupancyModelConfig model;
  std::string clock_domain;
  std::string digest;
  StructuralOccupancy structure;
  std::string verification_history_file;
  // Empty keeps every in-hull lidar hit occupied. A value is container_link Z.
  std::optional<double> cargo_support_z_max_m;
};
ObserverConfiguration load_configuration(const std::string& geometry_file,
                                         const std::string& config_file);
StructuralOccupancy load_structure_projection(const std::string& bytes,
    const GeometryDescriptor& geometry, double resolution);
}  // namespace uld_occ_observer
