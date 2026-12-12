#include "luggage_decision_core/carry_guide.hpp"
#include <algorithm>
#include <cmath>

namespace luggage_decision_core {
std::optional<Pose> pedestal_overflight(const Bounds& pedestal, const Contact& contact,
                                        const Pose& lift, const Pose& outside) {
  const auto& offset=contact.tool_from_collision_box;
  const auto& size=contact.collision_dimensions_wdh;
  if (lift.translation().z()<=outside.translation().z()) return std::nullopt;

  const Bounds goal=oriented_bounds(outside*offset,size);
  // Descend vertically only after the whole loaded footprint has cleared the pedestal.
  const bool clear_xy=(goal.lower.head<2>().array()>pedestal.upper.head<2>().array()).any() ||
                      (goal.upper.head<2>().array()<pedestal.lower.head<2>().array()).any();
  if (!clear_xy) return std::nullopt;

  // Bound the payload sweep on the original straight TCP segment. Split large
  // turns to avoid using a full diagonal as padding for the entire approach.
  const Eigen::Quaterniond begin(lift.linear()),end(outside.linear());
  const double angle=begin.angularDistance(end);
  constexpr double max_turn=5.*pi/180.;
  const Vector3 travel=outside.translation()-lift.translation();
  constexpr double max_step_m=.02;
  const double steps=std::max(angle/max_turn,travel.norm()/max_step_m);
  const int parts=static_cast<int>(std::clamp(std::ceil(steps),1.,128.));
  const double radius=offset.translation().norm()+.5*size.norm();
  const double turn_padding=radius*angle/(2.*parts);
  const Vector3 pad=travel.cwiseAbs()/(2.*parts)+Vector3::Constant(turn_padding);
  for (int i=0;i<parts;++i) {
    const double t=(i+.5)/parts;
    Pose mid=Pose::Identity();
    mid.translation()=lift.translation()+t*travel;
    mid.linear()=begin.slerp(t,end).toRotationMatrix();
    const Bounds box=oriented_bounds(mid*offset,size);
    if (!pedestal.overlaps({box.lower-pad,box.upper+pad})) continue;
    Pose via=outside;
    via.translation().z()=lift.translation().z();
    return via;
  }
  return std::nullopt;
}
}  // namespace luggage_decision_core
