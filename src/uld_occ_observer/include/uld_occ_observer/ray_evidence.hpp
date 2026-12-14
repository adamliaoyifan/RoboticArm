#pragma once

#include "uld_occ_observer/types.hpp"
#include <octomap/OcTreeKey.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <unordered_map>

namespace uld_occ_observer {

// Only Recorded and BoundedSurface can own a live map. Other policies are replay controls.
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

// Never extrapolate a horizontal
// patch from one saturated return or a line of returns at a vertical edge.
inline bool corroborated(const Cells<double>& heights, const octomap::OcTreeKey& key,
                         double height, int span=1, double tolerance=same_surface_m) {
  auto same = [&](int dx, int dy) {
    const octomap::OcTreeKey neighbor(key[0]+dx, key[1]+dy, key[2]);
    const auto other = heights.find(neighbor);
    return other != heights.end() && std::abs(other->second - height) <= tolerance;
  };
  bool x=false, y=false;
  for (int i=1; i<=span; ++i) {
    x = x || same(i,0) || same(-i,0);
    y = y || same(0,i) || same(0,-i);
  }
  if (x && y) return true;
  if (span==1) return false;
  // A sparse diagonal patch also spans two axes. A single line of
  // returns, including a diagonal edge, cannot establish a surface.
  int ax=0, ay=0;
  for (int i=-span; i<=span; ++i) for (int j=-span; j<=span; ++j) {
    if ((i==0 && j==0) || !same(i,j)) continue;
    if (ax*j!=ay*i) return true;
    ax=i;
    ay=j;
  }
  return false;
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
enum class Miss { Grazing, Uncertain, Through, Penetrating };
// The central half of a voxel excludes the boundary band in which a ray
// can clip the box edge. A distant horizontal pass also traverses the
// voxel even though it never crosses the horizontal plane.
inline Miss bounded(Miss kind, Vec3 origin, Vec3 delta, Vec3 centre,
                    double resolution, double surface_z) {
  if (kind == Miss::Uncertain && std::abs(delta.z) <= same_surface_m)
    return Miss::Penetrating;
  if (kind != Miss::Through || delta.z == 0.) return kind;
  const double t = (surface_z - origin.z) / delta.z;
  const double radius = resolution / 4.;
  if (t > 0. && t < 1. &&
      std::abs(origin.x + t*delta.x - centre.x) < radius &&
      std::abs(origin.y + t*delta.y - centre.y) < radius)
    return Miss::Penetrating;
  return kind;
}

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
                     double half, double surface_z, bool cargo_return, bool flat_patch=false) {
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
  // A far endpoint can be below the plane while the entire segment in
  // this voxel is above it. Require a tight local fit for this exception.
  if (flat_patch && delta.z < 0. && origin.z + exit*delta.z > surface_z + same_surface_m)
    return Miss::Grazing;
  if (origin.z + exit * delta.z < surface_z - .010 || dz < -.025)
    return Miss::Through;
  if (cargo_return && std::abs(dz) <= same_surface_m &&
      (1. - exit) * std::hypot(delta.x, delta.y) <= .040)
    return Miss::Grazing;
  return Miss::Uncertain;
}
}  // namespace ray_evidence
}  // namespace uld_occ_observer
