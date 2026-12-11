#pragma once
#include "luggage_decision_core/placement.hpp"
#include "luggage_decision_core/phase_scenes.hpp"
#include "luggage_decision_core/route.hpp"

namespace luggage_decision_core {
struct Opening {
  Pose container_from_opening=Pose::Identity();
  Eigen::Vector2d lower_uv=Eigen::Vector2d::Zero();
  Eigen::Vector2d upper_uv=Eigen::Vector2d::Zero();
};
struct JointAttempt { Binding binding; std::string reason; std::size_t route_legs=0; };
struct JointDraft {
  RouteDraft route;
  Binding selected;
  double predicted_volume_m3=0.;
  std::vector<JointAttempt> attempts;
  bool complete=false;
  std::string reason;
};
JointDraft decide(const SceneOwner&,const SceneGeometry&,const std::vector<Box>&,
                  const Opening&,const Joints&,const std::string&,DeadlineOwner&);
}  // namespace luggage_decision_core
