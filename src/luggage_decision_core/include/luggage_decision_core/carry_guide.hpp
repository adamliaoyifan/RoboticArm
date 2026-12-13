#pragma once
#include "luggage_decision_core/types.hpp"
#include <optional>

namespace luggage_decision_core {
// World poses. This optional waypoint changes search order only. All motion
// still needs IK, timed collision checks, tilt proof and native certification.
std::optional<Pose> pedestal_overflight(const Bounds& pedestal_world, const Contact& contact,
                                        const Pose& lift, const Pose& outside);
bool try_side_passage(const Bounds& pedestal, const Contact& contact, const Pose& world_from_opening,
                      const Eigen::Vector2d& low, const Eigen::Vector2d& high,
                      const Pose& lift, std::vector<Pose>& carry);
}  // namespace luggage_decision_core
