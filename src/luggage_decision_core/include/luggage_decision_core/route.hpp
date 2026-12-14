#pragma once
#include "luggage_decision_core/motion_port.hpp"
#include <luggage_msgs/srv/validate_route_v2.hpp>
#include <optional>

namespace luggage_decision_core {
struct RouteDraft {
  luggage_msgs::srv::ValidateRouteV2::Request request;
  std::array<MotionPath,6> paths;
  std::array<TiltProof,6> tilt;
  std::array<double,6> synthesis_s{}, sample_validation_s{};
  std::array<std::size_t,6> sampled_states{};
  std::optional<OpeningWitness> crossing;
  std::optional<luggage_msgs::msg::RouteLegV2> failed_timed_leg;
  std::size_t failed_leg_index=0, failed_sample_index=0;
  double raw_minimum_m=INFINITY;
  bool complete=false;
  std::string reason;
};
// Raw joint coordinates are never normalized. The returned quintic Hermite
// knots and <=10 ms samples describe the same curve; only final validation grants authority.
luggage_msgs::msg::RouteLegV2 time_parameterize(const MotionPath&, std::size_t leg_index,
                                             const std::function<bool()>& more={}, TimingLimits limits={});
std::optional<MotionPath> shorter_carry(const MotionPath&,const std::function<bool()>& more, TimingLimits limits={});
TiltProof prove_timed_leg_tilt(const luggage_msgs::msg::RouteLegV2&, const Pose& box_from_tool,
                              const std::function<Pose(const Joints&)>& fk,
                              const std::function<bool()>& more,
                              double limit_rad=10.*pi/180.);
RouteDraft generate_route(const std::array<const SceneOwner*,3>& scenes,
                          const std::array<std::vector<Pose>,6>& targets,
                          const Joints& start, const Pose& box_from_tool,
                          const std::string& request_id, DeadlineOwner& deadline,
                          const std::optional<Pose>& empty_exit=std::nullopt,
                          const MotionAttempt* motion=nullptr, TimingLimits limits={}, double margin=.002);
std::string serialize_route(const luggage_msgs::srv::ValidateRouteV2::Request&);
luggage_msgs::srv::ValidateRouteV2::Request deserialize_route(const std::string&);
void write_new_file(const std::string& path, const std::string& raw);
}  // namespace luggage_decision_core
