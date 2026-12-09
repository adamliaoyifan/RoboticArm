#include "uld_occ_observer/occupancy_grid.hpp"
#include "uld_occ_observer/geometry.hpp"
#include <octomap/OcTree.h>
#include <cmath>
#include <algorithm>
#include <limits>
#include <new>
#include <sstream>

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
        occupancy_threshold < clamping_max && clamping_max < 1.0))
    throw Error("INVALID_OCCUPANCY_MODEL");
}

bool OccupancyModelConfig::is_default() const {
  return prob_hit == 0.7 && prob_miss == 0.4 && occupancy_threshold == 0.5 &&
         clamping_min == 0.1192 && clamping_max == 0.971;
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

void OccupancyGrid::castFreeRay(OccupancyScan& scan, OccupancyDiagnostic& diagnostic,
                                const UldDomain& domain, const octomap::point3d& origin, octomap::KeyRay& ray,
                                const Vec3& endpoint_uld, const octomap::point3d& endpoint_om,
                                const octomap::OcTreeKey& endpoint_key, bool admit_occupied,
                                double free_ray_pullback_m) {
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
    if (domain.active(index)) scan.occupied_cells.insert(endpoint_key);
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
      ++endpoint_index;
      const auto point = domain.octomap_coordinates(endpoint);
      octomap::OcTreeKey endpoint_key;
      if (!tree_->coordToKeyChecked(point.x, point.y, point.z, endpoint_key))
        throw Error("ENDPOINT_OUT_OF_KEY_RANGE");
      castFreeRay(scan, diagnostic, domain, origin_point, ray, endpoint,
                  octomap::point3d(point.x, point.y, point.z), endpoint_key, hit,
                  options.free_ray_pullback_m);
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

void OccupancyGrid::applyKey(const octomap::OcTreeKey& key, bool hit,
                             std::vector<OccupancyMutation>& mutations) {
  const auto* before = tree_->search(key);
  const bool existed = before != nullptr;
  const float old_log_odds = existed ? before->getLogOdds() : 0.0f;
  const bool old_occupied = existed && tree_->isNodeOccupied(before);

  // Use the official sensor model and float arithmetic without a second tree
  // lookup. Never update the borrowed node: it may cover multiple finest cells.
  octomap::OcTreeNode value;
  value.setLogOdds(old_log_odds);
  if (hit) tree_->integrateHit(&value);
  else tree_->integrateMiss(&value);
  const float new_log_odds = value.getLogOdds();
  if (existed && old_log_odds == new_log_odds) return;

  tree_->setNodeValue(key, new_log_odds, true);
  mutations.push_back({cell_index_from_key(key), hit, existed, old_occupied,
                       tree_->isNodeOccupied(value), old_log_odds, new_log_odds});
}

std::vector<OccupancyMutation> OccupancyGrid::apply(const OccupancyScan& scan,
                                                    OccupancyDiagnostic& diagnostic) {
  if (!scan.complete_) throw Error("INCOMPLETE_OCCUPANCY_SCAN");
  std::vector<OccupancyMutation> mutations;
  {
    auto write_span = diagnostic.apply_span(ApplyPhase::WriteLoop);
    for (const auto& key : scan.free_cells) applyKey(key, false, mutations);
    for (const auto& key : scan.occupied_cells) applyKey(key, true, mutations);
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

void OccupancyGrid::reset() {
  tree_ = std::make_unique<octomap::OcTree>(resolution_);
  frame_visits_.clear();
  configure();
}

std::string OccupancyGrid::serialize() const {
  std::ostringstream stream(std::ios::binary);
  if (!tree_->write(stream)) throw Error("CHECKPOINT_FAILED");
  return stream.str();
}

OccupancyGrid OccupancyGrid::fromCheckpointBytes(const std::string& tree_bytes,
                                                 double expected_resolution,
                                                 OccupancyModelConfig model) {
  model.validate();
  std::istringstream stream(tree_bytes, std::ios::binary);
  std::unique_ptr<octomap::AbstractOcTree> raw(octomap::AbstractOcTree::read(stream));
  auto* restored = dynamic_cast<octomap::OcTree*>(raw.get());
  if (!restored || restored->getResolution() != expected_resolution || !stream)
    throw Error("INVALID_CHECKPOINT_TREE");
  restored->expand();
  raw.release();
  OccupancyGrid grid(expected_resolution, 64U * 1024U * 1024U, model);
  grid.tree_.reset(restored);
  grid.configure();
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
std::size_t OccupancyGrid::memoryUsage() const { return tree_->memoryUsage(); }
}  // namespace uld_occ_observer
