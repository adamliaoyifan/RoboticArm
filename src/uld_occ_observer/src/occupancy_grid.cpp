#include "uld_occ_observer/occupancy_grid.hpp"
#include "uld_occ_observer/geometry.hpp"
#include <octomap/OcTree.h>
#include <cmath>
#include <algorithm>
#include <limits>
#include <new>
#include <sstream>
#include <iomanip>

namespace uld_occ_observer {
CellIndex cell_index_from_key(const octomap::OcTreeKey& key) {
  return {static_cast<int>(key[0]) - 32768, static_cast<int>(key[1]) - 32768,
          static_cast<int>(key[2]) - 32768};
}

octomap::OcTreeKey key_from_cell_index(CellIndex index) {
  return {static_cast<octomap::key_type>(index.x + 32768),
          static_cast<octomap::key_type>(index.y + 32768),
          static_cast<octomap::key_type>(index.z + 32768)};
}

void OccupancyModelConfig::validate() const {
  if (!std::isfinite(prob_hit) || !std::isfinite(prob_miss) ||
      !std::isfinite(occupancy_threshold) || !std::isfinite(clamping_min) ||
      !std::isfinite(clamping_max) ||
      !(prob_hit > 0.5 && prob_hit < 1.0) ||
      !(prob_miss > 0.0 && prob_miss < 0.5) ||
      !(clamping_min > 0.0 && clamping_min < occupancy_threshold &&
        occupancy_threshold < clamping_max && clamping_max < 1.0) ||
      !std::isfinite(free_threshold()) || free_threshold() < clamping_min ||
      free_threshold() > occupancy_threshold)
    throw Error("INVALID_OCCUPANCY_MODEL");
}

bool OccupancyModelConfig::is_default() const {
  return prob_hit == 0.7 && prob_miss == 0.4 && occupancy_threshold == 0.5 &&
         clamping_min == 0.1192 && clamping_max == 0.971 && !hysteresis_enabled();
}

OccupancyGrid::OccupancyGrid(double resolution, std::size_t bitmap_limit_bytes,
                             OccupancyModelConfig model)
    : resolution_(resolution), model_(model),
      tree_(std::make_unique<octomap::OcTree>(resolution)),
      bitmap_limit_bytes_(bitmap_limit_bytes) {
  model_.validate();
  configure();
}

void OccupancyGrid::beginFrame(const UldDomain& domain) {
  const auto shape = domain.shape();
  std::size_t cells = 1;
  for (const int extent : {shape.x, shape.y, shape.z}) {
    if (extent <= 0 || cells > std::numeric_limits<std::size_t>::max() /
                                  static_cast<std::size_t>(extent))
      throw Error("FRAME_BITMAP_SIZE_OVERFLOW");
    cells *= static_cast<std::size_t>(extent);
  }
  const auto words = cells / 32 + (cells % 32 != 0);
  if (words > bitmap_limit_bytes_ / sizeof(std::uint64_t) ||
      words > frame_visits_.max_size())
    throw Error("FRAME_BITMAP_LIMIT_EXCEEDED");
  try {
    // Full reset includes cached inactive cells. No classification survives a frame,
    // failure, geometry change, or restoration of the probability tree.
    frame_visits_.assign(words, 0);
  } catch (const std::bad_alloc&) {
    throw Error("FRAME_BITMAP_ALLOCATION_FAILED");
  }
  frame_shape_ = shape;
}

OccupancyGrid::Visit OccupancyGrid::visitCell(CellIndex index, const UldDomain& domain) {
  if (index.x < 0 || index.y < 0 || index.z < 0 ||
      index.x >= frame_shape_.x || index.y >= frame_shape_.y || index.z >= frame_shape_.z)
    return Visit::Inactive;
  const auto linear = (static_cast<std::size_t>(index.z) * frame_shape_.y + index.y) *
                          frame_shape_.x + index.x;
  auto& word = frame_visits_[linear / 32];
  const auto shift = static_cast<unsigned>((linear % 32) * 2);
  const auto state = (word >> shift) & 3U;
  if (state != 0) return state == 2 ? Visit::RepeatedActive : Visit::Inactive;
  const bool active = domain.active(index);
  word |= static_cast<std::uint64_t>(active ? 2 : 1) << shift;
  return active ? Visit::FirstActive : Visit::Inactive;
}

void OccupancyGrid::configure() {
  tree_->setProbHit(model_.prob_hit);
  tree_->setProbMiss(model_.prob_miss);
  tree_->setOccupancyThres(model_.occupancy_threshold);
  tree_->setClampingThresMin(model_.clamping_min);
  tree_->setClampingThresMax(model_.clamping_max);
}

float OccupancyGrid::occupancy_threshold_log_odds() const {
  return octomap::logodds(static_cast<float>(model_.occupancy_threshold));
}

static std::uint16_t surface_slot(const octomap::OcTreeKey& key) {
  return static_cast<std::uint16_t>(octomap::OcTreeKey::KeyHash{}(key));
}

void OccupancyGrid::recordRay(OccupancyScan& scan, const octomap::OcTreeKey& key,
                              const UldDomain& domain, Vec3 delta, Vec3 endpoint,
                              bool cargo_return, const ray_evidence::Signature& signature) const {
  const auto prior = measured_z_.find(key);
  if (prior == measured_z_.end() && !ray_evidence::repeat(scan.policy_)) return;
  auto kind = ray_evidence::Miss::Through;
  if (prior != measured_z_.end()) {
    const bool bounded = scan.policy_ == RayPolicy::BoundedSurface;
    if (ray_evidence::needs_confirmation(scan.policy_) &&
        !ray_evidence::corroborated(measured_z_, key, prior->second, bounded ? 2 : 1,
                                    bounded ? resolution_ / 2 : ray_evidence::same_surface_m)) return;
    const auto cell = cell_index_from_key(key);
    const auto centre = domain.center(cell);
    // The broad patch tolerates sub-voxel noise. Only immediate neighbours
    // agreeing to a tenth of a cell justify ignoring a ray above the plane.
    const bool flat = bounded &&
        ray_evidence::corroborated(measured_z_, key, prior->second, 1, resolution_ / 10);
    kind = ray_evidence::classify(scan.origin_, delta, endpoint, centre, resolution_ / 2,
                                  prior->second, cargo_return, flat);
    if (bounded)
      kind = ray_evidence::bounded(kind, scan.origin_, delta, centre, resolution_, prior->second);
    // A return below the recorded voxel's bottom face in the same cell column
    // proves the ray traversed the recorded surface, so a grazing verdict
    // cannot protect it. BoundedSurface only; every other policy is untouched.
    const auto landing = domain.index_of(endpoint);
    if (bounded && kind == ray_evidence::Miss::Grazing && landing &&
        endpoint.z < centre.z - resolution_ / 2. &&
        landing->x == cell.x && landing->y == cell.y)
      kind = ray_evidence::Miss::Uncertain;
  }
  const ray_evidence::Evidence observation{kind, signature};
  auto [it, inserted] = scan.misses_.try_emplace(key, observation);
  if (!inserted && it->second < observation) it->second = observation;
}

// Compare in ray range, not voxel height. Both the reported point and the
// intersection must project into the flat floor, excluding the chamfer.
static bool matchesFloor(const UldDomain& domain, const Vec3& origin, const Vec3& point,
                         double range_error) {
  const double floor = domain.descriptor().floor_z;
  const double height = point.z - floor;
  const double dz = origin.z - point.z;
  if (range_error <= 0. || height < 0. || height > range_error || dz <= 0.) return false;
  const double dx = point.x - origin.x, dy = point.y - origin.y;
  const double scale = height / dz;
  if (scale * std::sqrt(dx*dx + dy*dy + dz*dz) > range_error) return false;
  return domain.contains({point.x, point.y, floor}) &&
         domain.contains({point.x + scale*dx, point.y + scale*dy, floor});
}

void OccupancyGrid::castFreeRay(OccupancyScan& scan, OccupancyDiagnostic& diagnostic,
                                const UldDomain& domain, const octomap::point3d& origin, octomap::KeyRay& ray,
                                const Vec3& endpoint_uld, const octomap::point3d& endpoint_om,
                                const octomap::OcTreeKey& endpoint_key, bool admit_occupied,
                                double free_ray_pullback_m, bool floor_return) {
  diagnostic.ray_attempted();
  ++scan.rays_attempted;
  ++scan.endpoints_used;
  bool skip_free = false;
  octomap::point3d free_target = endpoint_om;
  if (free_ray_pullback_m > 0.0) {
    const double dx = static_cast<double>(endpoint_om.x()) - static_cast<double>(origin.x());
    const double dy = static_cast<double>(endpoint_om.y()) - static_cast<double>(origin.y());
    const double dz = static_cast<double>(endpoint_om.z()) - static_cast<double>(origin.z());
    const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (dist <= free_ray_pullback_m) {
      skip_free = true;
      ++scan.pullback_short_rays;
    } else {
      const double scale = (dist - free_ray_pullback_m) / dist;
      free_target = octomap::point3d(
          static_cast<float>(static_cast<double>(origin.x()) + dx * scale),
          static_cast<float>(static_cast<double>(origin.y()) + dy * scale),
          static_cast<float>(static_cast<double>(origin.z()) + dz * scale));
    }
  }
  const Vec3 start = scan.origin_;
  const Vec3 delta{endpoint_uld.x-start.x, endpoint_uld.y-start.y, endpoint_uld.z-start.z};
  const bool record_surface = ray_evidence::surface(scan.policy_);
  const bool record_repeat = ray_evidence::repeat(scan.policy_);
  const auto signature = record_repeat ? ray_evidence::signature(start, delta)
                                       : ray_evidence::Signature{};
  if (!skip_free) {
    { auto ray_span = diagnostic.detail(ProfileStage::RayGeneration);
      if (!tree_->computeRayKeys(origin, free_target, ray)) throw Error("RAY_PREPARATION_FAILED");
    }
    auto filter_span = diagnostic.detail(ProfileStage::RayFilterDedup);
    const bool diagnose = diagnostic.enabled();
    if (diagnose) diagnostic.keys_generated(ray.size());
    bool saw_active = false;
    auto visit_key = [&](const octomap::OcTreeKey& key) {
      const auto index = cell_index_from_key(key);
      const auto visit = visitCell(index, domain);
      if (visit != Visit::Inactive) {
        const bool inserted = visit == Visit::FirstActive;
        if (inserted) scan.free_cells.push_back(key);
        if (record_repeat || (record_surface && scan.surface_keys_[surface_slot(key)]))
          recordRay(scan, key, domain, delta, endpoint_uld, admit_occupied, signature);
        if (diagnose) {
          saw_active = true;
          diagnostic.active_visit(inserted);
        }
      } else if (diagnose) {
        diagnostic.inactive_visit();
      }
    };
    if (free_ray_pullback_m <= 0.0) {
      for (const auto& key : ray) visit_key(key);
      // OctoMap excludes the terminal key. A ray ending on the static floor
      // observed its interior above the plane. Never clear a prior obstacle
      // with this extra visit. Ordinary hits in the scan still take priority.
      if (floor_return && !tree_->search(endpoint_key)) visit_key(endpoint_key);
    } else {
      const double pullback_sq = free_ray_pullback_m * free_ray_pullback_m;
      const double safe_margin = free_ray_pullback_m + resolution_;
      const double safe_margin_sq = safe_margin * safe_margin;
      auto safe_end = ray.end();
      while (safe_end != ray.begin()) {
        const auto prev = std::prev(safe_end);
        const auto center = tree_->keyToCoord(*prev);
        const double ex = static_cast<double>(center.x()) - static_cast<double>(endpoint_om.x());
        const double ey = static_cast<double>(center.y()) - static_cast<double>(endpoint_om.y());
        const double ez = static_cast<double>(center.z()) - static_cast<double>(endpoint_om.z());
        if (ex * ex + ey * ey + ez * ez < safe_margin_sq) safe_end = prev;
        else break;
      }
      for (auto it = ray.begin(); it != safe_end; ++it) visit_key(*it);
      for (auto it = safe_end; it != ray.end(); ++it) {
        const auto center = tree_->keyToCoord(*it);
        const double ex = static_cast<double>(center.x()) - static_cast<double>(endpoint_om.x());
        const double ey = static_cast<double>(center.y()) - static_cast<double>(endpoint_om.y());
        const double ez = static_cast<double>(center.z()) - static_cast<double>(endpoint_om.z());
        if (ex * ex + ey * ey + ez * ez >= pullback_sq) visit_key(*it);
      }
    }
    if (diagnose) diagnostic.classify_ray(saw_active);
  }
  if (admit_occupied && domain.contains(endpoint_uld)) {
    const auto index = cell_index_from_key(endpoint_key);
    if (domain.active(index)) {
      scan.occupied_cells.insert(endpoint_key);
      if (record_surface) {
        auto entry = scan.hit_z_.emplace(endpoint_key, endpoint_uld.z);
        entry.first->second = std::max(entry.first->second, endpoint_uld.z);
      }
    }
  }
}

static void clear_scan(OccupancyScan& scan) {
  scan.free_cells.clear();
  scan.occupied_cells.clear();
  scan.rays_attempted = 0;
  scan.endpoints_used = 0;
  scan.pullback_short_rays = 0;
}

void OccupancyGrid::collect(OccupancyScan& scan, const Vec3& origin_uld,
                                const std::vector<Vec3>& endpoints_uld, const UldDomain& domain,
                                OccupancyScanOptions options, OccupancyDiagnostic& diagnostic) {
  scan.complete_ = false;
  clear_scan(scan);
  if (applied_policy_ && *applied_policy_ != options.ray_policy)
    throw Error("RAY_POLICY_CHANGED_WITHOUT_RESET");
  scan.policy_ = options.ray_policy;
  scan.local_surface_ = options.local_surface && options.ray_policy == RayPolicy::Recorded;
  scan.hit_z_.clear();
  scan.misses_.clear();
  if (ray_evidence::surface(scan.policy_)) {
    scan.surface_keys_.reset();
    for (const auto& measured : measured_z_) scan.surface_keys_.set(surface_slot(measured.first));
  }
  scan.origin_ = origin_uld;
  if (scan.policy_ != RayPolicy::Recorded && options.discretize_endpoints)
    throw Error("RAY_POLICY_REQUIRES_MEASURED_ENDPOINTS");
  if (!std::isfinite(options.free_ray_pullback_m) || options.free_ray_pullback_m < 0.0)
    throw Error("INVALID_FREE_RAY_PULLBACK");
  if (options.structure_terminal && options.structure_terminal->size() != endpoints_uld.size())
    throw Error("STRUCTURE_TERMINAL_SIZE_MISMATCH");
  if (options.discretize_endpoints && !options.structure_terminal) {
    collectDiscretized(scan, origin_uld, endpoints_uld, domain, options.free_ray_pullback_m, diagnostic);
    scan.complete_ = true;
    return;
  }
  { auto span = diagnostic.span(ProfileStage::RayPreparation);
    beginFrame(domain);
    const auto origin = domain.octomap_coordinates(origin_uld);
    octomap::OcTreeKey origin_key;
    if (!tree_->coordToKeyChecked(origin.x, origin.y, origin.z, origin_key))
      throw Error("ORIGIN_OUT_OF_KEY_RANGE");
    const octomap::point3d origin_point(origin.x, origin.y, origin.z);
    octomap::KeyRay ray;
    std::size_t endpoint_index = 0;
    for (const auto& endpoint : endpoints_uld) {
      const bool hit = !options.structure_terminal || !(*options.structure_terminal)[endpoint_index];
      const bool floor_return = hit && matchesFloor(domain, origin_uld, endpoint,
                                                     options.lidar_floor_range_error_m);
      ++endpoint_index;
      const auto point = domain.octomap_coordinates(endpoint);
      octomap::OcTreeKey endpoint_key;
      if (!tree_->coordToKeyChecked(point.x, point.y, point.z, endpoint_key))
        throw Error("ENDPOINT_OUT_OF_KEY_RANGE");
      castFreeRay(scan, diagnostic, domain, origin_point, ray, endpoint,
                  octomap::point3d(point.x, point.y, point.z), endpoint_key, hit && !floor_return,
                  options.free_ray_pullback_m, floor_return);
    }
    diagnostic.free_keys_before_hit_removal(scan.free_cells.size());
    scan.free_cells.erase(std::remove_if(scan.free_cells.begin(), scan.free_cells.end(),
        [&](const octomap::OcTreeKey& key) { return scan.occupied_cells.count(key) != 0; }),
        scan.free_cells.end());
  }
  scan.complete_ = true;
}

void OccupancyGrid::collectDiscretized(OccupancyScan& scan, const Vec3& origin_uld,
                                                   const std::vector<Vec3>& endpoints_uld,
                                                   const UldDomain& domain, double free_ray_pullback_m,
                                                   OccupancyDiagnostic& diagnostic) {
  { auto span = diagnostic.span(ProfileStage::RayPreparation);
    beginFrame(domain);
    const auto origin = domain.octomap_coordinates(origin_uld);
    octomap::OcTreeKey origin_key;
    if (!tree_->coordToKeyChecked(origin.x, origin.y, origin.z, origin_key))
      throw Error("ORIGIN_OUT_OF_KEY_RANGE");
    struct Endpoint {
      Vec3 uld;
      octomap::point3d octomap;
      octomap::OcTreeKey key;
    };
    std::vector<Endpoint> endpoints;
    endpoints.reserve(endpoints_uld.size());
    for (const auto& endpoint : endpoints_uld) {
      const auto point = domain.octomap_coordinates(endpoint);
      octomap::OcTreeKey endpoint_key;
      if (!tree_->coordToKeyChecked(point.x, point.y, point.z, endpoint_key))
        throw Error("ENDPOINT_OUT_OF_KEY_RANGE");
      endpoints.push_back({endpoint, octomap::point3d(point.x, point.y, point.z), endpoint_key});
      if (domain.contains(endpoint)) {
        const auto index = cell_index_from_key(endpoint_key);
        if (domain.active(index)) scan.occupied_cells.insert(endpoint_key);
      }
    }
    std::vector<Endpoint> rays;
    octomap::KeySet seen_endpoints;
    for (const auto& endpoint : endpoints) {
      if (seen_endpoints.insert(endpoint.key).second) rays.push_back(endpoint);
    }
    const octomap::point3d origin_point(origin.x, origin.y, origin.z);
    octomap::KeyRay ray;
    for (const auto& endpoint : rays)
      castFreeRay(scan, diagnostic, domain, origin_point, ray, endpoint.uld, endpoint.octomap,
                  endpoint.key, false, free_ray_pullback_m);
    diagnostic.free_keys_before_hit_removal(scan.free_cells.size());
    scan.free_cells.erase(std::remove_if(scan.free_cells.begin(), scan.free_cells.end(),
        [&](const octomap::OcTreeKey& key) { return scan.occupied_cells.count(key) != 0; }),
        scan.free_cells.end());
  }
}

// A horizontal patch must span both axes in this scan. Ignore isolated hits and vertical edges.
static bool observedPatch(const octomap::KeySet& hits, const octomap::OcTreeKey& key) {
  unsigned sides = 0;
  int count = 0;
  for (int x = -2; x <= 2; ++x) {
    for (int y = -2; y <= 2; ++y) {
      const octomap::OcTreeKey neighbor(key[0] + x, key[1] + y, key[2]);
      if (!hits.count(neighbor)) continue;
      sides |= (x < 0 ? 1 : x > 0 ? 2 : 0) | (y < 0 ? 4 : y > 0 ? 8 : 0);
      if (++count >= 4 && sides == 15) return true;
    }
  }
  return false;
}

void OccupancyGrid::integrateMiss(octomap::OcTreeNode& node, const octomap::OcTreeKey& key,
                                  const OccupancyScan& scan, bool old_occupied) {
  // Preserve the archived live profile as a separate control. Experimental
  // policies replace this rule completely, including Repeat on its own.
  if (scan.policy_ == RayPolicy::Recorded) {
    if (scan.local_surface_ && old_occupied && observedPatch(scan.occupied_cells, key))
      node.setLogOdds(std::max(tree_->getClampingThresMinLog(),
                               node.getLogOdds() + tree_->getProbMissLog() / 8.0f));
    else
      tree_->integrateMiss(&node);
    return;
  }
  if (!old_occupied && scan.policy_ == RayPolicy::BoundedSurface) {
    tree_->integrateMiss(&node);
    return;
  }
  const auto observation = scan.misses_.find(key);
  if (scan.policy_ == RayPolicy::BoundedSurface) {
    if (observation != scan.misses_.end() &&
        observation->second.kind != ray_evidence::Miss::Penetrating) {
      if (observation->second.kind == ray_evidence::Miss::Grazing) return;
      // The endpoint can be below a top even if the ray merely clips its
      // edge. Only contradict such a miss with current same-plane returns.
      const double height = measured_z_.at(key);
      for (int i=-2; i<=2; ++i) for (int j=-2; j<=2; ++j) {
        const octomap::OcTreeKey neighbor(key[0]+i,key[1]+j,key[2]);
        const auto hit = scan.hit_z_.find(neighbor);
        if (hit!=scan.hit_z_.end() && std::abs(hit->second - height) <= resolution_ / 2) return;
      }
    }
    // A repeated penetration still clears a surrounded cell.
    if (ray_evidence::contested(scan.hit_z_, key))
      node.setLogOdds(std::max(tree_->getClampingThresMinLog(),
                               node.getLogOdds() + tree_->getProbMissLog() * .5f));
    else
      tree_->integrateMiss(&node);
    return;
  }
  if (observation == scan.misses_.end()) {
    tree_->integrateMiss(&node);
    return;
  }
  const auto& evidence = observation->second;
  if (old_occupied && evidence.kind == ray_evidence::Miss::Grazing) return;
  if (ray_evidence::repeat(scan.policy_)) {
    const auto previous = last_miss_.find(key);
    if (previous != last_miss_.end() && previous->second == evidence.signature) return;
    last_miss_[key] = evidence.signature;
  }
  if (old_occupied && evidence.kind == ray_evidence::Miss::Uncertain) {
    const float floor = occupancy_threshold_log_odds() + .15f;
    // A negative observation can never raise occupancy.
    node.setLogOdds(std::min(node.getLogOdds(),
        std::max(floor, node.getLogOdds() + tree_->getProbMissLog() / 16.f)));
    return;
  }
  tree_->integrateMiss(&node);
}

void OccupancyGrid::applyKey(const octomap::OcTreeKey& key, bool hit, const OccupancyScan& scan,
                             std::vector<OccupancyMutation>& mutations) {
  const auto* before = tree_->search(key);
  const bool existed = before != nullptr;
  const float old_log_odds = existed ? before->getLogOdds() : 0.0f;
  const auto index = cell_index_from_key(key);
  const bool old_occupied = existed &&
      (tree_->isNodeOccupied(before) || retained_occupied_.count(index));

  // Use the official sensor model and float arithmetic without a second tree
  // lookup. Never update the borrowed node: it may cover multiple finest cells.
  octomap::OcTreeNode value;
  value.setLogOdds(old_log_odds);
  if (hit) {
    tree_->integrateHit(&value);
    if (ray_evidence::repeat(scan.policy_)) last_miss_.erase(key);
    // Keep measured heights even before saturation. Surface protection
    // still requires independent neighbours on both axes at ray time.
    if (ray_evidence::surface(scan.policy_) &&
        (scan.policy_ == RayPolicy::BoundedSurface || !ray_evidence::needs_confirmation(scan.policy_) ||
         value.getLogOdds() >= tree_->getClampingThresMaxLog() || measured_z_.count(key)))
      measured_z_[key] = scan.hit_z_.at(key);
  } else {
    integrateMiss(value, key, scan, old_occupied);
  }
  const float new_log_odds = value.getLogOdds();
  const bool classified = model_.hysteresis_enabled() && old_occupied
      ? new_log_odds > octomap::logodds(static_cast<float>(model_.free_threshold()))
      : tree_->isNodeOccupied(value);
  if ((hit || old_occupied) && !classified && ray_evidence::surface(scan.policy_)) measured_z_.erase(key);
  if (existed && old_log_odds == new_log_odds && old_occupied == classified) return;

  if (classified && !tree_->isNodeOccupied(value)) retained_occupied_.insert(index);
  else retained_occupied_.erase(index);

  tree_->setNodeValue(key, new_log_odds, true);
  mutations.push_back({cell_index_from_key(key), hit, existed, old_occupied,
                       classified, old_log_odds, new_log_odds});
}

std::vector<OccupancyMutation> OccupancyGrid::apply(const OccupancyScan& scan,
                                                    OccupancyDiagnostic& diagnostic) {
  if (!scan.complete_) throw Error("INCOMPLETE_OCCUPANCY_SCAN");
  if (applied_policy_ && *applied_policy_ != scan.policy_)
    throw Error("RAY_POLICY_CHANGED_WITHOUT_RESET");
  applied_policy_ = scan.policy_;
  std::vector<OccupancyMutation> mutations;
  {
    auto write_span = diagnostic.apply_span(ApplyPhase::WriteLoop);
    for (const auto& key : scan.free_cells) applyKey(key, false, scan, mutations);
    for (const auto& key : scan.occupied_cells) applyKey(key, true, scan, mutations);
  }
  // Lazy leaf writes leave ancestors stale. Complete maintenance before Store
  // can update blocks, publish an identity, take a snapshot or checkpoint.
  // This is intentionally per changed frame: no deferred pruning/memory debt.
  if (!mutations.empty()) {
    { auto inner_span = diagnostic.apply_span(ApplyPhase::InnerUpdate);
      tree_->updateInnerOccupancy(); }
    { auto prune_span = diagnostic.apply_span(ApplyPhase::Prune);
      tree_->prune(); }
  }
  diagnostic.record_apply_counts(scan.free_cells.size() + scan.occupied_cells.size(),
                                 mutations.size());
  return mutations;
}

void OccupancyGrid::configure_elevation(const UldDomain& domain, ElevationConfig config) {
  config.validate();
  elevation_config_ = config;
  floor_z_container_ = domain.descriptor().floor_z;
  const auto nx = static_cast<std::size_t>(domain.shape().x);
  const auto count = config.enabled ? nx * domain.shape().y : 0;
  columns_.assign(count, {});
  elevation_.assign(count, ElevationStats{floor_z_container_});
  // A restored tree retains occupancy, never continuous observations.
  if (count && tree_->size()) forEachLeaf([&](CellIndex i, float) {
    auto& highest = columns_[nx * i.y + i.x].highest;
    if (i.z > highest && occupied(i)) highest = i.z;
  });
}

void OccupancyGrid::update_elevation(const UldObservation& frame, const UldDomain& domain,
    const std::vector<std::uint8_t>& terminals, double floor_error_m,
    const OccupancyScan& scan, const std::vector<OccupancyMutation>& mutations) {
  if (columns_.empty()) return;
  constexpr double kIncidenceQualityRatio = .75;
  const auto nx = static_cast<std::size_t>(domain.shape().x);
  for (const auto& m : mutations) {
    if (m.old_occupied == m.occupied) continue;
    const auto offset = nx * m.index.y + m.index.x;
    auto& column = columns_[offset];
    auto& highest = column.highest;
    if (m.occupied) {
      if (m.index.z <= highest) continue;
      highest = m.index.z;
    } else {
      if (m.index.z != highest) continue;
      while (--highest >= 0 && !occupied({m.index.x, m.index.y, highest})) {}
    }
    elevation_[offset] = ElevationStats{floor_z_container_};
    column.best_cos = 0.;
  }
  // Mutations omit saturated hits. Use the original continuous endpoints and
  // the admitted hit set, including non-representatives in discretized scans.
  for (std::size_t p = 0; p < frame.points.size(); ++p) {
    const auto& point = frame.points[p];
    if ((!terminals.empty() && terminals[p]) || !domain.contains(point) ||
        matchesFloor(domain, frame.origin, point, floor_error_m)) continue;
    const auto local = domain.octomap_coordinates(point);
    octomap::OcTreeKey key;
    if (!tree_->coordToKeyChecked(local.x, local.y, local.z, key) ||
        !scan.occupied_cells.count(key)) continue;
    const auto i = cell_index_from_key(key);
    const auto offset = nx * i.y + i.x;
    auto& column = columns_[offset];
    if (i.z < column.highest || frame.identity.stamp_ns < elevation_[offset].last_stamp_ns) continue;
    const double dz = frame.origin.z - point.z;
    const double dist = std::hypot(frame.origin.x - point.x, frame.origin.y - point.y, dz);
    const double cos_th = dist > 1e-6 && dz > 0. ? dz / dist : 0.;
    if (cos_th < column.best_cos * kIncidenceQualityRatio) continue;
    column.scan_best_cos = std::max(column.scan_best_cos, cos_th);
    column.scan_sum_z_container += point.z;
    ++column.scan_hits;
  }
  for (std::size_t i = 0; i < columns_.size(); ++i) {
    auto& column = columns_[i];
    if (!column.scan_hits) continue;
    if (column.best_cos > 0. && column.best_cos < column.scan_best_cos * kIncidenceQualityRatio)
      elevation_[i] = ElevationStats{floor_z_container_};
    column.best_cos = std::max(column.best_cos, column.scan_best_cos);
    const double mean_z_container = std::clamp(column.scan_sum_z_container / column.scan_hits,
                                               floor_z_container_, domain.descriptor().ceiling_z);
    if (elevation_[i].observe(mean_z_container, frame.identity.stamp_ns, elevation_config_))
      column.best_cos = 0.;
    column.scan_hits = 0;
    column.scan_sum_z_container = 0.;
    column.scan_best_cos = 0.;
  }
}

std::size_t OccupancyGrid::elevation_bytes() const {
  return columns_.capacity() * sizeof(Column) + elevation_.capacity() * sizeof(ElevationStats);
}

void OccupancyGrid::reset() {
  std::fill(columns_.begin(), columns_.end(), Column{});
  std::fill(elevation_.begin(), elevation_.end(), ElevationStats{floor_z_container_});
  tree_ = std::make_unique<octomap::OcTree>(resolution_);
  frame_visits_.clear();
  retained_occupied_.clear();
  applied_policy_.reset();
  measured_z_.clear();
  last_miss_.clear();
  configure();
}

std::string OccupancyGrid::serialize() const {
  // Historical ray evidence has no field in the production checkpoint.
  if (applied_policy_ && *applied_policy_ != RayPolicy::Recorded)
    throw Error("OFFLINE_RAY_POLICY_NOT_SERIALIZABLE");
  std::ostringstream stream(std::ios::binary);
  if (!tree_->write(stream)) throw Error("CHECKPOINT_FAILED");
  if (!model_.hysteresis_enabled()) return stream.str();
  // Versioned internal tree envelope: old M0 bytes stay identical. A hysteretic
  // restore requires this sidecar; inferring band state from odds is ambiguous.
  const auto tree = stream.str();
  std::ostringstream envelope;
  envelope << "uld-occ-hysteresis-v1\n" << std::setprecision(17)
           << model_.free_threshold() << ' ' << model_.occupancy_threshold << ' '
           << tree.size() << ' ' << retained_occupied_.size() << '\n' << tree;
  for (const auto& i : retained_occupied_) envelope << i.x << ' ' << i.y << ' ' << i.z << '\n';
  return envelope.str();
}

OccupancyGrid OccupancyGrid::fromCheckpointBytes(const std::string& tree_bytes,
                                                 double expected_resolution,
                                                 OccupancyModelConfig model) {
  model.validate();
  std::string tree_payload = tree_bytes;
  std::set<CellIndex> retained;
  const std::string prefix = "uld-occ-hysteresis-v1\n";
  const bool envelope = tree_bytes.compare(0, prefix.size(), prefix) == 0;
  if (envelope != model.hysteresis_enabled()) throw Error("CHECKPOINT_HYSTERESIS_POLICY_MISMATCH");
  if (envelope) {
    std::istringstream input(tree_bytes.substr(prefix.size()));
    double free, occupied;
    std::size_t bytes, count;
    if (!(input >> free >> occupied >> bytes >> count) || input.get() != '\n' ||
        free != model.free_threshold() || occupied != model.occupancy_threshold ||
        bytes > tree_bytes.size() || count > tree_bytes.size()/6)
      throw Error("INVALID_CHECKPOINT_HYSTERESIS");
    tree_payload.resize(bytes);
    if (!input.read(tree_payload.data(), bytes)) throw Error("INVALID_CHECKPOINT_HYSTERESIS");
    for (std::size_t n=0; n<count; ++n) {
      CellIndex i;
      if (!(input >> i.x >> i.y >> i.z) || i.x<0 || i.y<0 || i.z<0 ||
          i.x>=32768 || i.y>=32768 || i.z>=32768 || !retained.insert(i).second)
        throw Error("INVALID_CHECKPOINT_HYSTERESIS");
    }
    input >> std::ws;
    if (!input.eof()) throw Error("INVALID_CHECKPOINT_HYSTERESIS");
  }
  std::istringstream stream(tree_payload, std::ios::binary);
  std::unique_ptr<octomap::AbstractOcTree> raw(octomap::AbstractOcTree::read(stream));
  auto* restored = dynamic_cast<octomap::OcTree*>(raw.get());
  if (!restored || restored->getResolution() != expected_resolution || !stream)
    throw Error("INVALID_CHECKPOINT_TREE");
  restored->expand();
  raw.release();
  OccupancyGrid grid(expected_resolution, 64U * 1024U * 1024U, model);
  grid.tree_.reset(restored);
  grid.applied_policy_ = RayPolicy::Recorded;
  grid.configure();
  for (const auto& i : retained) {
    const auto* node = grid.tree_->search(key_from_cell_index(i));
    if (!node || grid.tree_->isNodeOccupied(node) ||
        node->getLogOdds() <= octomap::logodds(static_cast<float>(model.free_threshold())))
      throw Error("INVALID_CHECKPOINT_HYSTERESIS_CELL");
  }
  grid.retained_occupied_ = std::move(retained);
  return grid;
}

void OccupancyGrid::validateLeaves(const UldDomain& domain) const {
  const float min_lo = octomap::logodds(static_cast<float>(model_.clamping_min)) - 1e-6f;
  const float max_lo = octomap::logodds(static_cast<float>(model_.clamping_max)) + 1e-6f;
  for (auto it = tree_->begin_leafs(); it != tree_->end_leafs(); ++it) {
    const auto index = cell_index_from_key(it.getKey());
    if (!domain.active(index) || !std::isfinite(it->getLogOdds()) ||
        it->getLogOdds() < min_lo || it->getLogOdds() > max_lo)
      throw Error("INVALID_CHECKPOINT_CELL");
  }
}

void OccupancyGrid::forEachLeaf(const std::function<void(CellIndex, float)>& visit) const {
  for (auto it = tree_->begin_leafs(); it != tree_->end_leafs(); ++it)
    visit(cell_index_from_key(it.getKey()), it->getLogOdds());
}

std::size_t OccupancyGrid::nodeCount() const { return tree_->size(); }
bool OccupancyGrid::occupied(CellIndex index) const {
  const auto* node = tree_->search(key_from_cell_index(index));
  return node && (tree_->isNodeOccupied(node) || retained_occupied_.count(index));
}
std::size_t OccupancyGrid::memoryUsage() const {
  return tree_->memoryUsage() + elevation_bytes() + retained_occupied_.size() * (sizeof(CellIndex) + 4*sizeof(void*));
}
}  // namespace uld_occ_observer
