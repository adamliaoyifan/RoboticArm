#pragma once
#include "luggage_decision_core/motion_port.hpp"
#include <json/json.h>

namespace luggage_decision_core {
class MotionProtocolError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};
std::unique_ptr<MotionPort> configure_motion(const Json::Value& request,Json::Value& result);
}  // namespace luggage_decision_core
