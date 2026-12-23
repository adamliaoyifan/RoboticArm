#pragma once
#include "luggage_decision_core/types.hpp"
#include <optional>

namespace luggage_decision_core {
inline constexpr double opening_curve_margin_m=.05;

struct HeightBand { double lower,upper; };
std::vector<HeightBand> passage_bands(const SceneGeometry& geometry, const Bounds& sweep,
                                     HeightBand limits);
bool cargo_passage(const SceneGeometry& geometry,const Contact& contact,const Bounds& pedestal,
                   const Pose& gate,const Eigen::Vector2d& low,const Eigen::Vector2d& high,
                   const Pose& lift,std::vector<Pose>& carry);
struct VerticalProfile {
  double entry_m=.15, retreat_m=.25, crossing_m=.15;
  bool fixed_crossing=false;  // Requested height, even when crossing equals entry.
};
std::vector<VerticalProfile> vertical_alternatives(double headroom_m);
// World poses. This optional waypoint changes search order only. All motion
// still needs IK, timed collision checks, tilt proof and native certification.
std::optional<Pose> pedestal_overflight(const Bounds& pedestal_world, const Contact& contact,
                                        const Pose& lift, const Pose& outside);
std::optional<Pose> lateral_turn(const Bounds& pedestal, const Contact& contact, const Pose& gate,
                                 const Eigen::Vector2d& low, const Eigen::Vector2d& high,
                                 const Pose& lift, Pose turn);
bool try_side_passage(const Bounds& pedestal, const Contact& contact, const Pose& world_from_opening,
                      const Eigen::Vector2d& low, const Eigen::Vector2d& high,
                      const Pose& lift, std::vector<Pose>& carry);
}  // namespace luggage_decision_core
