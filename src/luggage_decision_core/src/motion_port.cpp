#include "luggage_decision_core/motion_port.hpp"
#include <algorithm>

namespace luggage_decision_core {
bool bind_raw_endpoints(MotionPath& path,const Joints& start,const Joints& goal) {
  constexpr double tolerance_rad=.001;
  if(path.knots.size()<2)return false;
  for(std::size_t j=0;j<6;++j)
    if(!(std::abs(path.knots.front()[j]-start[j])<=tolerance_rad &&
         std::abs(path.knots.back()[j]-goal[j])<=tolerance_rad))return false;
  path.knots.front()=start;
  path.knots.back()=goal;
  return true;
}

OpeningWitness check_opening_crossing(const WorldOpening& opening,const Contact& contact,
                                      const std::vector<double>& positions,
                                      const std::function<Pose(const Joints&)>& fk,
                                      const std::function<bool()>& more) {
  OpeningWitness result;
  if(positions.size()<12 || positions.size()%6) {
    result.failure="CARRY_OPENING_SAMPLES";return result;
  }
  const Pose opening_from_world=opening.world_from_opening.inverse();
  for(std::size_t offset=0;offset<positions.size();offset+=6) {
    result.failed_sample=offset/6;
    if(!more()) {result.failure="ROUTE_DEADLINE";return result;}
    Joints q;
    std::copy_n(positions.begin()+offset,6,q.begin());
    const auto box=oriented_bounds(opening_from_world*fk(q)*contact.tool_from_collision_box,
                                   contact.collision_dimensions_wdh);
    if(!box.lower.allFinite() || !box.upper.allFinite() ||
       (offset==0 && box.upper.x()>=0.) ||
       (offset+6==positions.size() && box.lower.x()<=0.)) {
      result.failure="CARRY_OPENING_NOT_TRAVERSED";return result;
    }
    if(box.upper.x()<0. || box.lower.x()>0.)continue;
    ++result.intersecting_samples;
    const double clearance=std::min((box.lower.tail<2>()-opening.lower_uv).minCoeff(),
                                    (opening.upper_uv-box.upper.tail<2>()).minCoeff());
    result.minimum_clearance_m=std::min(result.minimum_clearance_m,clearance);
    if(clearance<0.) {result.failure="CARRY_OPENING_PAYLOAD_FIT";return result;}
  }
  if(!result.intersecting_samples)result.failure="CARRY_OPENING_NOT_TRAVERSED";
  return result;
}
}
