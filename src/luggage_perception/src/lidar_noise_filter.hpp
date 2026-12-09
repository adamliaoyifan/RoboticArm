#pragma once
#include "lidar_fk_deskew.hpp"
#include <cstddef>
#include <vector>

namespace luggage_lidar {

// Physical flying-pixel / edge-veil filter applied in raw sensor coordinates
// BEFORE FK deskew, where each point's ray direction from sensor origin is exact.
struct VeilFilterConfig {
  bool enabled = false;
  double angle_bin_rad = 0.015;     // Polar 2D bin angular resolution (~0.86 deg).
  double max_ray_angle_deg = 8.0;   // Max angle between neighbor delta and ray for collinearity.
  double min_depth_jump_m = 0.04;   // Minimum radial jump triggering veil classification.
};

// O(N) integer voxel-hash radius outlier filter applied AFTER FK deskew and
// robot/payload self-masking on each motion-compensated slice.
struct VoxelRorConfig {
  bool enabled = false;
  double voxel_size_m = 0.02;       // 2 cm voxel grid (3x3x3 neighborhood covers +/-2..3 cm).
  std::size_t min_neighbors = 3;    // Required other points (excluding self) in 3x3x3 neighborhood.
};

struct NoiseFilterConfig {
  VeilFilterConfig veil;
  VoxelRorConfig ror;
};

struct VeilFilterResult {
  std::vector<Point> points;
  std::size_t veil_removed = 0;
};

struct RorFilterResult {
  std::vector<Point> points;
  std::size_t ror_removed = 0;
};

void validate_veil_config(const VeilFilterConfig& config);
void validate_ror_config(const VoxelRorConfig& config);
void validate_noise_filter_config(const NoiseFilterConfig& config);

// Stage 1 (pre-deskew): rejects ray-collinear edge flying pixels without modifying
// raw acquisition timing metadata.
VeilFilterResult filter_veil_points(const std::vector<Point>& admitted_points,
                                    const VeilFilterConfig& config);

// Stage 2 (post-deskew, post-self-mask): rejects isolated noise specks using an
// O(N) voxel-hash 3x3x3 neighbor count per unique occupied voxel.
RorFilterResult filter_voxel_ror(const std::vector<Point>& slice_points,
                                 const VoxelRorConfig& config);

}  // namespace luggage_lidar
