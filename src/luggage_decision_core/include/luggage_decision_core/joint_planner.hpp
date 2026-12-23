#pragma once
#include "luggage_decision_core/binding_rounds.hpp"
#include "luggage_decision_core/carry_guide.hpp"
#include "luggage_decision_core/phase_scenes.hpp"
#include "luggage_decision_core/route.hpp"
#include <map>
#include <set>

namespace luggage_decision_core {
struct ScheduledRound {
  std::size_t contact_rank;
  BindingRound jobs;
};
std::vector<ScheduledRound> schedule_bindings(const SceneGeometry&,std::vector<BindingRound>,
                                              bool reserve_clear);

struct Opening {
  Pose container_from_opening=Pose::Identity();
  Eigen::Vector2d lower_uv=Eigen::Vector2d::Zero();
  Eigen::Vector2d upper_uv=Eigen::Vector2d::Zero();
};
struct EndpointProbe {
  std::string endpoint, reason;
  Pose target=Pose::Identity();
  Joints seed{}, solution{};
  std::vector<Joints> seeds;
  double position_error_m=0., orientation_error_rad=0.;
  std::size_t iterations=0;
  bool valid=false;
  double raw_branch_distance_rad=0.;
};
struct JointAttempt {
  Binding binding;
  bool pedestal_overflight=false;
  std::string reason;
  std::size_t route_legs=0;
  std::vector<EndpointProbe> endpoints;
  std::size_t failed_leg_index=0;
  MotionPath failed_motion;
  std::array<double,6> synthesis_s{}, sample_validation_s{};
  std::string guide_id, lateral_variant;
};
struct PlacementCounts {
  using XY=std::pair<double,double>;
  std::set<XY> xy;
  std::map<std::pair<double,int>,std::set<XY>> by_layer_yaw;
  void record(const Placement& placement) {
    const auto center=placement.container_from_box.translation();
    const XY point{center.x(),center.y()};
    xy.insert(point);
    by_layer_yaw[{placement.envelope.lower.z(),placement.directed_yaw_deg}].insert(point);
  }
};

struct SearchDiagnostics {
  PlacementCounts generated, admitted, visited, selected;
  std::size_t lookahead_expanded=0;
  struct Jobs { std::size_t available=0, visited=0; };
  std::map<std::pair<std::size_t,std::size_t>,Jobs> jobs;
  std::size_t proposed=0, filtered=0, prescreened=0, routed=0;
  struct Endpoint {
    std::size_t probes=0, ik_calls=0;
    std::map<std::string,std::size_t> terminal_failures;
    double wall_s=0.;
  };
  std::map<std::pair<std::string,std::size_t>,Endpoint> endpoints;
  std::size_t prefix_hits=0, prefix_failures=0, ik_calls_saved=0, checks_saved=0;
  std::size_t memo_hits=0, memo_ik_calls_saved=0;
  std::size_t route_prefix_hits=0, route_samples_saved=0;
  double placement_s=0., binding_s=0., scenes_s=0., guides_s=0., prescreen_s=0., route_s=0.;
  std::string deadline_phase;
};

struct JointDraft {
  SearchDiagnostics search;
  RouteDraft route;
  Binding selected;
  std::array<std::string,3> phase_identities;
  Pose entry=Pose::Identity(), retreat=Pose::Identity();
  double predicted_volume_m3=0.;
  double ik_prescreen_s=0.;
  double synthesis_s=0., sample_validation_s=0.;
  double online_check_s=0.;
  std::vector<JointAttempt> attempts;
  std::vector<std::pair<std::string,std::string>> grouped_bindings;
  std::optional<ChosenVertical> chosen_vertical;
  bool complete=false;
  std::string reason;
};
enum class GuidePosition { curve_clearance, inset, preferred, centered };
// Six-leg carry targets for one binding. Profile offsets are release-relative;
// the release origin is the settled tool pose lifted by the binding's gap.
std::optional<std::array<std::vector<Pose>,6>> guide_targets(const SceneGeometry& geometry,
                                            const Binding& binding, const Opening& opening,
                                            GuidePosition position, VerticalProfile profile);
struct RoutePrefix;
// Account checks on the actual owner used for each leg, including temporary lifts.
RouteDraft generate_route(const std::array<const SceneOwner*,3>&,const std::array<std::vector<Pose>,6>&,
                          const Joints&,const Pose&,const std::string&,DeadlineOwner&,const std::optional<Pose>&,
                          const MotionAttempt*,TimingLimits,double margin,double& check_s,
                          std::unique_ptr<const RoutePrefix>* cache=nullptr);
JointDraft decide(const SceneOwner&,SceneGeometry,const std::vector<Box>&,
                  const Opening&,const Joints&,const std::string&,DeadlineOwner&,
                  bool replay_first_attempt_only,const MotionSelection& motion,
                  const SearchConfig& config = {});
}  // namespace luggage_decision_core
