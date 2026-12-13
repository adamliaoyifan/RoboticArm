#pragma once

#include "uld_occ_observer/types.hpp"
#include <octomap/OcTreeKey.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <unordered_map>

namespace uld_occ_observer {

// Experimental policies are selected by offline callers only. An unset policy
// preserves the recorded observer's local_surface behaviour for the control.
enum class RayPolicy { Recorded, Surface, Repeat, SurfaceRepeat, ConfirmedSurface, BoundedSurface };

namespace ray_evidence {
using Signature = std::array<int, 6>;
template<class T>
using Cells = std::unordered_map<octomap::OcTreeKey, T, octomap::OcTreeKey::KeyHash>;

inline bool needs_confirmation(RayPolicy policy) {
  return policy == RayPolicy::ConfirmedSurface || policy == RayPolicy::BoundedSurface;
}

inline bool surface(RayPolicy policy) {
  return policy == RayPolicy::Surface || policy == RayPolicy::SurfaceRepeat ||
         needs_confirmation(policy);
}
inline bool repeat(RayPolicy policy) {
  return policy == RayPolicy::Repeat || policy == RayPolicy::SurfaceRepeat;
}

constexpr double same_surface_m = .008;

// A stricter offline control for clutter. Never extrapolate a horizontal
// patch from one saturated return or a line of returns at a vertical edge.
inline bool corroborated(const Cells<double>& heights, const octomap::OcTreeKey& key,
                         double height) {
  auto same = [&](int dx, int dy) {
    const octomap::OcTreeKey neighbor(key[0]+dx, key[1]+dy, key[2]);
    const auto other = heights.find(neighbor);
    return other != heights.end() && std::abs(other->second - height) <= same_surface_m;
  };
  return (same(1,0) || same(-1,0)) && (same(0,1) || same(0,-1));
}

// Opposing current returns on both horizontal axes contradict a clear ray.
// Exclude diagonal clutter and require measured heights to agree across the patch.
inline bool contested(const Cells<double>& hits, const octomap::OcTreeKey& key) {
  double low = INFINITY;
  double high = -INFINITY;
  for (int axis : {0, 1}) {
    for (int sign : {-1, 1}) {
      auto neighbor = key;
      neighbor[axis] += sign;
      auto hit = hits.find(neighbor);
      if (hit == hits.end()) {
        neighbor[axis] += sign;
        hit = hits.find(neighbor);
      }
      if (hit == hits.end()) return false;
      low = std::min(low, hit->second);
      high = std::max(high, hit->second);
    }
  }
  return high - low <= same_surface_m;
}

// In a single frame a through ray outweighs weak evidence. Ties pick a
// deterministic signature, independent of input point order. Hits win last.
enum class Miss { Grazing, Uncertain, Through };
struct Evidence {
  Miss kind;
  Signature signature;
  bool operator<(const Evidence& other) const {
    return kind != other.kind ? kind < other.kind : signature < other.signature;
  }
};

inline Signature signature(Vec3 origin, Vec3 delta) {
  constexpr double angular_bucket = 3.14159265358979323846 / 900.;  // 0.2 degrees
  const double horizontal = std::hypot(delta.x, delta.y);
  auto bucket = [](double value, double step) {
    return static_cast<int>(std::round(value / step));
  };
  return {bucket(origin.x, .005), bucket(origin.y, .005), bucket(origin.z, .005),
          (bucket(std::atan2(delta.y, delta.x), angular_bucket) + 1800) % 1800,
          bucket(std::atan2(delta.z, horizontal), angular_bucket),
          bucket(std::hypot(horizontal, delta.z), .030)};
}

// Surface Z is the last measured LiDAR endpoint height in this voxel,
// in container_link. No cell centre, shape completion or support authority.
inline Miss classify(Vec3 origin, Vec3 delta, Vec3 endpoint, Vec3 centre,
                     double half, double surface_z, bool cargo_return) {
  double exit = 1.;
  auto clip = [&](double start, double direction, double mid) {
    if (direction != 0.) {
      const double face = mid + std::copysign(half, direction);
      exit = std::min(exit, (face - start) / direction);
    }
  };
  clip(origin.x, delta.x, centre.x);
  clip(origin.y, delta.y, centre.y);
  clip(origin.z, delta.z, centre.z);
  const double dz = endpoint.z - surface_z;
  if (origin.z + exit * delta.z < surface_z - .010 || dz < -.025)
    return Miss::Through;
  if (cargo_return && std::abs(dz) <= same_surface_m &&
      (1. - exit) * std::hypot(delta.x, delta.y) <= .040)
    return Miss::Grazing;
  return Miss::Uncertain;
}
}  // namespace ray_evidence
}  // namespace uld_occ_observer
