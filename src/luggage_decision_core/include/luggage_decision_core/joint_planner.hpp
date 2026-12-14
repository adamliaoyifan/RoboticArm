#pragma once
#include "luggage_decision_core/placement.hpp"
#include "luggage_decision_core/carry_guide.hpp"
#include "luggage_decision_core/phase_scenes.hpp"
#include "luggage_decision_core/route.hpp"

namespace luggage_decision_core {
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
  std::string guide_id;
};
struct JointDraft {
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
JointDraft decide(const SceneOwner&,SceneGeometry,const std::vector<Box>&,
                  const Opening&,const Joints&,const std::string&,DeadlineOwner&,
                  bool replay_first_attempt_only,const MotionSelection& motion,
                  const SearchConfig& config = {});
}  // namespace luggage_decision_core
