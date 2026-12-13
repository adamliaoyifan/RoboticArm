#pragma once
#include "luggage_decision_core/deadline.hpp"
#include <luggage_msgs/srv/validate_route_v2.hpp>
#include <memory>
#include <string>

namespace luggage_decision_core {
struct CertificationResult {
  bool accepted=false, native_all_valid=false, capture_complete=false;
  std::string reason, request_path, request_sha256, response_path, response_sha256;
  double rpc_s=0., capture_s=0., elapsed_s=0.;
  std::size_t request_bytes=0, response_bytes=0, workers_active=0;
};

// One synchronous client, owned for the CLI lifetime and readied before t0.
// Its private FastRTPS callbacks copy the actual RMW payload, including padding.
// Other RMW implementations are refused because their wire boundary differs.
class CertificationAdapter {
 public:
  explicit CertificationAdapter(const std::string& service="/validate_route_v2");
  ~CertificationAdapter();
  CertificationAdapter(const CertificationAdapter&)=delete;
  CertificationAdapter& operator=(const CertificationAdapter&)=delete;
  bool wait_for_service(double timeout_s);
  CertificationResult certify(luggage_msgs::srv::ValidateRouteV2::Request& request,
                              DeadlineOwner& deadline, const std::string& capture_folder,
                              const std::string& expected_model_sha256);
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace luggage_decision_core
