#pragma once
#include "luggage_decision_core/route.hpp"

namespace luggage_decision_core {
// The enclosing ContactSearch pins the box, pickup, alignment and loaded
// scenes. No scene, departure monitor or per-attempt timing escapes a leg.
struct RoutePrefix {
  MemoryReservation storage;
  std::array<MotionPath,3> paths;
  std::array<luggage_msgs::msg::RouteLegV2,3> legs;
  std::array<std::size_t,3> sampled_states;
  TiltProof lift_tilt;
  double raw_minimum_m;

  std::array<Pose,3> targets;
  Joints start, approach;
  Pose binding;
  std::optional<Pose> empty_exit;
  TimingLimits limits;
  double margin, lower_margin_m;
  bool guarded;

  RoutePrefix(DeadlineOwner&,const RouteDraft&,const std::array<std::vector<Pose>,6>&,
              const Joints&,const Pose&,const std::optional<Pose>&,const MotionAttempt&,TimingLimits,double);
  bool matches(const std::array<std::vector<Pose>,6>&,const Joints&,const Pose&,
               const std::optional<Pose>&,const MotionAttempt&,TimingLimits,double) const;
  void restore(RouteDraft&) const;
};
using RoutePrefixCache=std::unique_ptr<const RoutePrefix>;
}  // namespace luggage_decision_core
