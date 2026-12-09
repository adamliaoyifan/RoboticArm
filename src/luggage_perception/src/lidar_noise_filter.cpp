#include "lidar_noise_filter.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <unordered_map>

namespace luggage_lidar {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;
constexpr double kDegToRad = kPi / 180.0;
constexpr std::uint32_t kNoIndex = std::numeric_limits<std::uint32_t>::max();
constexpr std::int64_t kCoordBias = 1LL << 20;      // Signed 21-bit offset per axis.
constexpr std::int64_t kCoordLimit = (1LL << 20) - 2;
constexpr std::uint64_t kEmptyVoxelKey = std::numeric_limits<std::uint64_t>::max();

std::uint64_t pack_voxel_key(std::int64_t ix, std::int64_t iy, std::int64_t iz) {
  const std::uint64_t ux = static_cast<std::uint64_t>(ix + kCoordBias) & 0x1FFFFFULL;
  const std::uint64_t uy = static_cast<std::uint64_t>(iy + kCoordBias) & 0x1FFFFFULL;
  const std::uint64_t uz = static_cast<std::uint64_t>(iz + kCoordBias) & 0x1FFFFFULL;
  return (ux << 42) | (uy << 21) | uz;
}

std::uint64_t mix_hash(std::uint64_t key) {
  key ^= key >> 33;
  key *= 0xff51afd7ed558ccdULL;
  key ^= key >> 33;
  key *= 0xc4ceb9fe1a85ec53ULL;
  key ^= key >> 33;
  return key;
}

// Flat open-addressed hash table for O(N) integer voxel counts without per-node heap allocations.
struct VoxelCountTable {
  struct Slot {
    std::uint64_t key = kEmptyVoxelKey;
    std::uint32_t count = 0;
  };
  std::vector<Slot> slots;
  std::size_t mask = 0;

  explicit VoxelCountTable(std::size_t expected_entries) {
    std::size_t cap = 64;
    const std::size_t target = std::max<std::size_t>(32, expected_entries * 2);
    while (cap < target) cap <<= 1;
    slots.resize(cap);
    mask = cap - 1;
  }

  std::size_t increment(std::uint64_t key) {
    std::size_t pos = static_cast<std::size_t>(mix_hash(key)) & mask;
    while (true) {
      auto& slot = slots[pos];
      if (slot.key == kEmptyVoxelKey) {
        slot.key = key;
        slot.count = 1;
        return pos;
      }
      if (slot.key == key) {
        ++slot.count;
        return pos;
      }
      pos = (pos + 1) & mask;
    }
  }

  std::uint32_t find_count(std::uint64_t key) const {
    std::size_t pos = static_cast<std::size_t>(mix_hash(key)) & mask;
    while (true) {
      const auto& slot = slots[pos];
      if (slot.key == kEmptyVoxelKey) return 0;
      if (slot.key == key) return slot.count;
      pos = (pos + 1) & mask;
    }
  }
};

}  // namespace

void validate_veil_config(const VeilFilterConfig& config) {
  if (!std::isfinite(config.angle_bin_rad) || config.angle_bin_rad <= 0.0 ||
      config.angle_bin_rad > kPi / 2.0)
    throw std::invalid_argument("INVALID_VEIL_ANGLE_BIN");
  if (!std::isfinite(config.max_ray_angle_deg) || config.max_ray_angle_deg <= 0.0 ||
      config.max_ray_angle_deg >= 90.0)
    throw std::invalid_argument("INVALID_VEIL_MAX_RAY_ANGLE");
  if (!std::isfinite(config.min_depth_jump_m) || config.min_depth_jump_m <= 0.0)
    throw std::invalid_argument("INVALID_VEIL_MIN_DEPTH_JUMP");
}

void validate_ror_config(const VoxelRorConfig& config) {
  if (!std::isfinite(config.voxel_size_m) || config.voxel_size_m <= 0.0)
    throw std::invalid_argument("INVALID_ROR_VOXEL_SIZE");
}

void validate_noise_filter_config(const NoiseFilterConfig& config) {
  validate_veil_config(config.veil);
  validate_ror_config(config.ror);
}

VeilFilterResult filter_veil_points(const std::vector<Point>& admitted_points,
                                    const VeilFilterConfig& config) {
  validate_veil_config(config);
  VeilFilterResult result;
  if (!config.enabled || admitted_points.empty()) {
    result.points = admitted_points;
    return result;
  }

  const std::size_t n = admitted_points.size();
  const int n_az = std::max(1, static_cast<int>(std::ceil(kTwoPi / config.angle_bin_rad)));
  const int n_el = std::max(1, static_cast<int>(std::ceil(kPi / config.angle_bin_rad)));
  const double inv_bin = 1.0 / config.angle_bin_rad;
  const double cos_max = std::cos(config.max_ray_angle_deg * kDegToRad);
  const double cos_max_sq = cos_max * cos_max;
  const double min_jump = config.min_depth_jump_m;

  struct PolarSample {
    double range;
    Eigen::Vector3d unit_ray;
    int az;
    int el;
  };
  std::vector<PolarSample> samples(n);

  const std::size_t total_bins = static_cast<std::size_t>(n_az) * static_cast<std::size_t>(n_el);
  const bool use_flat = total_bins <= 262144u;
  std::vector<std::uint32_t> flat_head;
  std::unordered_map<std::uint64_t, std::uint32_t> sparse_head;
  std::vector<std::uint32_t> next(n, kNoIndex);

  if (use_flat) {
    flat_head.assign(total_bins, kNoIndex);
  } else {
    sparse_head.reserve(n);
  }

  for (std::size_t i = 0; i < n; ++i) {
    const Eigen::Vector3d& p = admitted_points[i].xyz;
    const double r = p.norm();
    const Eigen::Vector3d u = r > 0.0 ? (p / r).eval() : Eigen::Vector3d::UnitX();
    const double az = std::atan2(p.y(), p.x());  // [-pi, pi]
    const double el = std::asin(std::clamp(u.z(), -1.0, 1.0));  // [-pi/2, pi/2]
    int ia = static_cast<int>(std::floor((az + kPi) * inv_bin));
    if (ia < 0) ia = 0;
    else if (ia >= n_az) ia = n_az - 1;
    int ie = static_cast<int>(std::floor((el + 0.5 * kPi) * inv_bin));
    if (ie < 0) ie = 0;
    else if (ie >= n_el) ie = n_el - 1;
    samples[i] = {r, u, ia, ie};

    if (use_flat) {
      const std::size_t bin = static_cast<std::size_t>(ie) * static_cast<std::size_t>(n_az) +
                              static_cast<std::size_t>(ia);
      next[i] = flat_head[bin];
      flat_head[bin] = static_cast<std::uint32_t>(i);
    } else {
      const std::uint64_t bin = (static_cast<std::uint64_t>(ie) << 32) |
                                static_cast<std::uint32_t>(ia);
      auto it = sparse_head.find(bin);
      if (it == sparse_head.end()) {
        sparse_head.emplace(bin, static_cast<std::uint32_t>(i));
      } else {
        next[i] = it->second;
        it->second = static_cast<std::uint32_t>(i);
      }
    }
  }

  result.points.reserve(n);
  // A one-sided edge jump rejects only isolated flying pixels (<2 transverse surface neighbors).
  // A point sandwiched between BOTH a closer and a farther ray-collinear jump (classic mixed-edge
  // veil curtain) requires stronger 2D surface support (>=4) to survive.
  constexpr int kOneSidedSupportThreshold = 2;
  constexpr int kSandwichedSupportThreshold = 4;

  for (std::size_t i = 0; i < n; ++i) {
    const auto& s = samples[i];
    const Eigen::Vector3d& pi = admitted_points[i].xyz;
    int surface_support = 0;
    bool has_closer_jump = false;
    bool has_farther_jump = false;

    for (int de = -1; de <= 1 && surface_support < kSandwichedSupportThreshold; ++de) {
      const int ne = s.el + de;
      if (ne < 0 || ne >= n_el) continue;
      for (int da = -1; da <= 1 && surface_support < kSandwichedSupportThreshold; ++da) {
        int na = s.az + da;
        if (na < 0) na += n_az;
        else if (na >= n_az) na -= n_az;

        std::uint32_t j = kNoIndex;
        if (use_flat) {
          j = flat_head[static_cast<std::size_t>(ne) * static_cast<std::size_t>(n_az) +
                        static_cast<std::size_t>(na)];
        } else {
          const std::uint64_t bin = (static_cast<std::uint64_t>(ne) << 32) |
                                    static_cast<std::uint32_t>(na);
          const auto it = sparse_head.find(bin);
          if (it != sparse_head.end()) j = it->second;
        }

        while (j != kNoIndex) {
          if (j != i) {
            const Eigen::Vector3d d = admitted_points[j].xyz - pi;
            const double d_norm2 = d.squaredNorm();
            const double signed_dr = samples[j].range - s.range;
            const double dr = std::abs(signed_dr);
            if (d_norm2 <= 1e-12) {
              ++surface_support;
              if (surface_support >= kSandwichedSupportThreshold) break;
            } else {
              const double d_par = std::abs(d.dot(s.unit_ray));
              const bool collinear = (d_par * d_par) >= (cos_max_sq * d_norm2);
              if (dr >= min_jump && collinear) {
                if (signed_dr < 0.0) has_closer_jump = true;
                else has_farther_jump = true;
              } else if (dr < min_jump && !collinear) {
                ++surface_support;
                if (surface_support >= kSandwichedSupportThreshold) break;
              }
            }
          }
          j = next[j];
        }
      }
    }

    const bool is_sandwiched_veil =
        has_closer_jump && has_farther_jump && surface_support < kSandwichedSupportThreshold;
    const bool is_isolated_veil =
        (has_closer_jump || has_farther_jump) && surface_support < kOneSidedSupportThreshold;
    if (is_sandwiched_veil || is_isolated_veil) {
      ++result.veil_removed;
    } else {
      result.points.push_back(admitted_points[i]);
    }
  }

  return result;
}

RorFilterResult filter_voxel_ror(const std::vector<Point>& slice_points,
                                 const VoxelRorConfig& config) {
  validate_ror_config(config);
  RorFilterResult result;
  if (!config.enabled || slice_points.empty() || config.min_neighbors == 0) {
    result.points = slice_points;
    return result;
  }

  const std::size_t n = slice_points.size();
  const double inv_voxel = 1.0 / config.voxel_size_m;

  struct UniqueVoxel {
    std::int64_t ix;
    std::int64_t iy;
    std::int64_t iz;
    std::size_t slot_index;
  };

  VoxelCountTable table(n);
  std::vector<std::size_t> point_slot(n, 0);
  std::vector<UniqueVoxel> unique_voxels;
  unique_voxels.reserve(std::min<std::size_t>(n, 4096));

  for (std::size_t i = 0; i < n; ++i) {
    const Eigen::Vector3d& p = slice_points[i].xyz;
    const auto ix = static_cast<std::int64_t>(std::floor(p.x() * inv_voxel));
    const auto iy = static_cast<std::int64_t>(std::floor(p.y() * inv_voxel));
    const auto iz = static_cast<std::int64_t>(std::floor(p.z() * inv_voxel));
    if (std::abs(ix) > kCoordLimit || std::abs(iy) > kCoordLimit || std::abs(iz) > kCoordLimit)
      throw std::runtime_error("ROR_COORDINATE_OUT_OF_RANGE");
    const std::uint64_t key = pack_voxel_key(ix, iy, iz);
    const std::size_t slot_index = table.increment(key);
    point_slot[i] = slot_index;
    if (table.slots[slot_index].count == 1) {
      unique_voxels.push_back({ix, iy, iz, slot_index});
    }
  }

  // Evaluate 3x3x3 neighborhood once per unique occupied voxel instead of per point.
  std::vector<std::uint8_t> keep_slot(table.slots.size(), 0);
  const std::size_t required_total = config.min_neighbors + 1;
  for (const auto& v : unique_voxels) {
    std::size_t total = 0;
    for (int dx = -1; dx <= 1 && total < required_total; ++dx) {
      for (int dy = -1; dy <= 1 && total < required_total; ++dy) {
        for (int dz = -1; dz <= 1 && total < required_total; ++dz) {
          total += table.find_count(pack_voxel_key(v.ix + dx, v.iy + dy, v.iz + dz));
        }
      }
    }
    if (total >= required_total) keep_slot[v.slot_index] = 1;
  }

  result.points.reserve(n);
  for (std::size_t i = 0; i < n; ++i) {
    if (keep_slot[point_slot[i]]) {
      result.points.push_back(slice_points[i]);
    } else {
      ++result.ror_removed;
    }
  }
  return result;
}

}  // namespace luggage_lidar
