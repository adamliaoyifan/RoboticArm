#pragma once
#include "luggage_decision_core/motion.hpp"

namespace luggage_decision_core {
enum class FreeLeg { align, carry };
struct WorldOpening {
  Pose world_from_opening;
  Eigen::Vector2d lower_uv, upper_uv;
};
struct LegQuery {
  FreeLeg phase;
  const std::string& request_id;
  const SceneOwner& scene;
  Joints start, goal;
  std::vector<Joints> guides;
  const WorldOpening& opening;
  double deadline_monotonic;
};

// Synchronous geometric proposals only. The route owner retimes and checks both backends.
class MotionPort {
 public:
  virtual ~MotionPort()=default;
  virtual MotionPath propose(const LegQuery&)=0;
};
struct MotionSelection {
  // An explicit traditional comparison uses the same crossing witness without a port.
  MotionPort* external=nullptr;
};
using AcceptedEndpoints=std::array<std::vector<Joints>,6>;
struct MotionAttempt {
  MotionPort* external;
  const SceneOwner& alignment_scene;
  const AcceptedEndpoints& accepted;
  WorldOpening opening;
  const Contact& contact;
  bool require_opening_knot=false;
  const Box* box=nullptr;
};

struct OpeningWitness {
  std::size_t intersecting_samples=0;
  double minimum_clearance_m=INFINITY;
  std::size_t failed_sample=0;
  std::string failure;
};
bool bind_raw_endpoints(MotionPath&,const Joints& start,const Joints& goal);
// Opening +X points inward. Test the entire projected payload at each plane intersection sample.
OpeningWitness check_opening_crossing(const WorldOpening&,const Contact&,
                                      const std::vector<double>& timed_positions,
                                      const std::function<Pose(const Joints&)>& fk,
                                      const std::function<bool()>& more);
}
