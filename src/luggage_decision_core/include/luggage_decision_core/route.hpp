#pragma once
#include "luggage_decision_core/motion.hpp"
#include <luggage_msgs/srv/validate_route_v2.hpp>

namespace luggage_decision_core {
struct RouteDraft {
  luggage_msgs::srv::ValidateRouteV2::Request request;
  std::array<MotionPath,6> paths;
  std::array<TiltProof,6> tilt;
  std::array<double,6> synthesis_s{}, sample_validation_s{};
  std::array<std::size_t,6> sampled_states{};
  double raw_minimum_m=INFINITY;
  bool complete=false;
  std::string reason;
};
RouteDraft generate_route(const std::array<const SceneOwner*,3>& scenes,
                          const std::array<std::vector<Pose>,6>& targets,
                          const Joints& start, const Pose& box_from_tool,
                          const std::string& request_id, DeadlineOwner& deadline);
std::string serialize_route(const luggage_msgs::srv::ValidateRouteV2::Request&);
luggage_msgs::srv::ValidateRouteV2::Request deserialize_route(const std::string&);
void write_new_file(const std::string& path, const std::string& raw);
}  // namespace luggage_decision_core
