#include "luggage_decision_core/carry_guide.hpp"
#include <algorithm>
#include <cmath>

namespace luggage_decision_core {
std::vector<VerticalProfile> vertical_alternatives(double headroom_m) {
  std::vector<VerticalProfile> choices;
  if (!std::isfinite(headroom_m) || headroom_m>=.25) return choices;
  for (double h : {.08,.05,.035,.02}) {
    if (h>headroom_m) continue;
    for (double crossing : {-.02,0.}) choices.push_back({h,h,crossing});
    if (h>.02) {
      choices.push_back({h,.02,-.02});
      choices.push_back({.02,h,-.02});
    }
  }
  return choices;
}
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
std::optional<Pose> lateral_turn(const Bounds& pedestal, const Contact& contact, const Pose& world_from_opening,
                                 const Eigen::Vector2d& low, const Eigen::Vector2d& high,
                                 const Pose& lift, Pose turn) {
  turn.translation().z()=lift.translation().z();
  const Pose local=world_from_opening.inverse();
  const auto bounds=oriented_bounds(local*turn*contact.tool_from_collision_box,contact.collision_dimensions_wdh);
  constexpr double inset=.05;
  if (bounds.lower.z()<low.y() || bounds.upper.z()>high.y() ||
      bounds.upper.y()-bounds.lower.y()+2.*inset>high.x()-low.x()) return std::nullopt;
  const Vector3 center=local*((pedestal.lower+pedestal.upper)*.5);
  const double shift=center.y()>=(low.x()+high.x())*.5
      ? low.x()+inset-bounds.lower.y() : high.x()-inset-bounds.upper.y();
  turn.translation()+=shift*world_from_opening.linear().col(1);
  return turn;
}
bool try_side_passage(const Bounds& pedestal, const Contact& contact, const Pose& world_from_opening,
                      const Eigen::Vector2d& low, const Eigen::Vector2d& high,
                      const Pose& lift, std::vector<Pose>& carry) {
  if (carry.size()!=4 || lift.translation().z()<=carry.front().translation().z()) return false;
  const auto& offset=contact.tool_from_collision_box;
  const auto& size=contact.collision_dimensions_wdh;
  const Bounds outside=oriented_bounds(carry.front()*offset,size);
  if ((outside.lower.head<2>().array()>pedestal.upper.head<2>().array()).any() ||
      (outside.upper.head<2>().array()<pedestal.lower.head<2>().array()).any()) return false;

  const auto turn=lateral_turn(pedestal,contact,world_from_opening,low,high,lift,carry.front());
  if (!turn) return false;
  Pose plane=carry[1], above=carry.back();
  plane.translation().z()=above.translation().z()=lift.translation().z();
  carry={*turn,plane,above,carry.back()};
  return true;
}
}  // namespace luggage_decision_core
