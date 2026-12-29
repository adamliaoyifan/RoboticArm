#pragma once

#include <Eigen/Geometry>
#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace luggage_decision_core {
using Vector3 = Eigen::Vector3d;
using Pose = Eigen::Isometry3d;
using Joints = std::array<double, 6>;
constexpr double pi = 3.14159265358979323846;

struct Bounds {
  Vector3 lower = Vector3::Zero();
  Vector3 upper = Vector3::Zero();
  bool contains(const Bounds& other) const;
  bool overlaps(const Bounds& other) const {
    return lower.z() < other.upper.z() && upper.z() > other.lower.z() &&
           lower.x() < other.upper.x() && upper.x() > other.lower.x() &&
           lower.y() < other.upper.y() && upper.y() > other.lower.y();
  }
};

// All support/hull/placed coordinates are container-ABSOLUTE. Dimensions are sizes.
// Measured signed end direction (stack-margin-01 P1): the world/container yaw
// of the box's measured lower (wheel) end on its long axis. yaw_rad points at
// that end in (-pi, pi]; uncertainty_rad is the angular half-width the
// measurement certifies; kind names the measured evidence source (never a
// rectangle symmetry angle). Absent evidence stays indeterminate and directed
// stacking fails closed rather than guessing a sign.
struct DirectionEvidence {
  double yaw_rad = 0.;
  std::string kind;
  double uncertainty_rad = 0.;
  double confidence = 0.;
};
inline constexpr char native_support[] = "native_horizontal_contact_v1";
inline constexpr char continuous_support[] = "continuous_plane_contact_v2";
struct SupportThresholds {
  double max_predicted_settlement_m=0., contact_upper_epsilon_m=0., coplanarity_band_m=0.;
  double max_plane_rms_m=0., max_plane_tilt_rad=0.;
};
struct PhysicalSupport {
  double physical_z_container, plane_rms_m, mean_var_z_m2, tilt_rad;
  double settlement_m, max_settlement_m;
  int layer_id;
  std::string owner_id;
};
struct SupportPatch {
  Bounds bounds;
  double z_container = 0.;
  bool observed = false;
  std::string authority;
  bool predicted=false;
  // Bottom observed free, upper column incomplete. Never certifies a stack gap.
  bool floor_only=false;
  // Measured signed end direction of the box bearing through this surface,
  // container frame, or none when unmeasured. A measured surface only
  // admits measured anti-parallel alternation.
  std::optional<DirectionEvidence> measured_direction;
  bool non_bearing=false;
  std::optional<PhysicalSupport> physical;
  bool usable() const { return observed || predicted; }
};
struct CollisionBox {
  Pose pose;
  Vector3 dimensions;
  bool overlaps(const Bounds& query, double tolerance_m=1e-12) const;
};
struct BlockedVolume : Bounds {
  // Legacy untyped bounds are always strict. Typed runs preserve voxel state.
  enum class Kind { legacy, unknown, occupied };
  Kind kind = Kind::legacy;
  Eigen::Vector3i begin = Eigen::Vector3i::Zero(), end = Eigen::Vector3i::Zero();
  BlockedVolume(Vector3 low, Vector3 high) : Bounds{low,high} {}
  BlockedVolume(const Bounds& run, Kind state, const Vector3& origin, double pitch);
};
struct PlacedBox {
  std::string id;
  Bounds bounds;
  std::optional<CollisionBox> collision;
  bool overlaps(const Bounds& query) const {
    return collision ? collision->overlaps(query) : bounds.overlaps(query);
  }
};
struct Contact {
  Vector3 offset_box_m = Vector3::Zero();
  Pose box_from_tool = Pose::Identity();
  std::string observation_id;
  // Already frozen by the observation/envelope adapter; dimensions are not nominal size.
  Vector3 collision_dimensions_wdh = Vector3::Zero();
  Pose tool_from_collision_box = Pose::Identity();
  Vector3 contact_point_tool_m = Vector3::Zero();
  double lower_margin_m=0.;
  std::size_t contact_index=0;  // Assigned before filtering by binding_rounds.
};
struct Box {
  std::string id;
  std::string pickup_object_id;
  Vector3 dimensions_wdh = Vector3::Zero();
  Pose world_from_pick_box = Pose::Identity();
  std::vector<Contact> contacts;
  // Measured signed end direction of THIS box in its own body frame, or
  // none when unmeasured. Required for stacking on a measured surface.
  std::optional<DirectionEvidence> bearing_direction;
  bool guarded_pickup_departure=false;
};
struct WristReach {
  Vector3 shoulder_world;
  Vector3 wrist_in_tool;
  double radius_m;

  bool permits(const Pose& world_from_tool) const {
    return (world_from_tool*wrist_in_tool-shoulder_world).norm() <= radius_m;
  }
};
struct SceneGeometry {
  std::optional<WristReach> release_reach;
  Bounds hull;
  std::optional<double> opening_center_z;
  double min_support_ratio=1.;
  double surface_pitch_m=0.;
  Eigen::Vector2d surface_origin_xy=Eigen::Vector2d::Zero();
  double hull_margin_m=0., top_clearance_m=0.;
  // Evaluation-only extra horizontal (x,y) wall setback; never changes z.
  double eval_placement_inset_m=0.;
  // Convex hull halfspaces n.dot(p) <= offset, including chamfers.
  std::vector<std::pair<Vector3, double>> hull_planes;
  Pose world_from_container = Pose::Identity();
  std::vector<SupportPatch> supports;
  // XY rectangles at the lowest clear container Z. Never supply contact.
  std::vector<Bounds> clearance_columns;
  std::vector<PlacedBox> placed;
  // Unknown and occupied non-cargo volumes; unknown is never presumed free.
  std::vector<BlockedVolume> blocked;
  std::string identity;
  std::string support_policy=native_support, elevation_evidence_digest;
  SupportThresholds support_thresholds;
};
struct Placement {
  std::string box_id;
  Pose container_from_box = Pose::Identity();
  Bounds envelope;
  int directed_yaw_deg = 0;
  double support_ratio = 0.;
  std::string support_authority;
  // Adaptive only: release gaps that passed admission and contact binding.
  // Empty means the legacy single 50 mm release offset.
  std::vector<double> admissible_gaps_m;
  // Set only when a measured bearing surface certified the anti-parallel
  // alternation of this placement's measured end direction. Never set
  // without measured evidence on every contact patch.
  bool stack_alternated = false;
  int layer_id=-1;
  std::array<double,2> predicted_settlement_interval_m{};
  double max_predicted_settlement_m() const { return predicted_settlement_interval_m[1]; }
  std::string elevation_evidence_digest;
};
struct Binding {
  Placement placement;
  Contact contact;
  Pose world_from_pick_tool = Pose::Identity();
  // Settled-baseline tool pose. The actual release pose is this pose lifted
  // by release_gap_m along container +Z.
  Pose world_from_release_tool = Pose::Identity();
  double release_gap_m = .05;
};
// Requested per-guide offsets. Crossing is relative to the settled tool pose;
// entry and retreat are relative to the actual release tool pose.
struct RequestedVerticalProfile {
  double crossing_above_settled_m = 0.;
  double entry_above_release_m = 0.;
  double retreat_above_release_m = 0.;
};
struct VerticalPolicy {
  // Absent request field means legacy: single 50 mm gap and the built-in
  // guide ladder. There is no explicit legacy mode value.
  bool adaptive = false;
  std::string guide_family = "legacy";
  std::string digest;
  std::vector<double> release_gap_candidates_m;
  std::vector<RequestedVerticalProfile> profiles;
  std::optional<double> max_combined_release_drop_m;
};
struct ChosenVertical {
  double release_gap_m = 0.;
  double crossing_above_settled_m = 0.;
  double entry_above_release_m = 0.;
  double retreat_above_release_m = 0.;
  // "p<N>" requested profile N (0-based request order); "g<N>" legacy-position
  // nominal fallback N in fixed order [curve_clearance+overflight,
  // curve_clearance, inset+overflight, inset, preferred+overflight, preferred,
  // centered+overflight, centered]; "c<N>" cargo guide N in order
  // [curve_clearance, preferred, centered].
  std::string guide_id;
};
struct TimingLimits {
  double velocity = .3;
  double acceleration = .5;
};
struct SearchConfig {
  std::size_t beam_width = 8;
  std::size_t lookahead_depth = 3;
  std::size_t placements_per_box = 64;
  std::size_t contacts_per_box = 32;
  std::size_t memory_limit_bytes = 2147483648ULL;
  TimingLimits timing{};
  bool require_opening_knot=false;
  double tool_arm_planning_margin_m=.002;
  VerticalPolicy vertical{};
};
void require_pose(const Pose& value);
void require_box(const Box& box);
Bounds oriented_bounds(const Pose& pose, const Vector3& dimensions);
std::string sha256(const std::string& raw);
}  // namespace luggage_decision_core
