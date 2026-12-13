#pragma once
#include "luggage_decision_core/placement.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <tuple>

namespace luggage_decision_core {
using SelectionKey = std::tuple<int64_t,bool,int64_t,int64_t,int64_t,int64_t,double,std::string,int,int64_t,int64_t>;
inline int64_t score_bin(double value, double quantum) {
  const long double rounded=std::round(static_cast<long double>(value)/quantum);
  if (!std::isfinite(rounded) || rounded <= -0x1p63L ||
      rounded >= 0x1p63L)
    throw std::invalid_argument("INVALID_SELECTION_SCORE");
  return static_cast<int64_t>(rounded);
}
inline bool potential_base(const SceneGeometry& geometry,const Placement& pose,const std::vector<Box>& boxes) {
  const double pitch=geometry.volume_pitch_m;
  if(!(pitch>0.)) return false;
  const auto& b=pose.envelope;
  const double level=(b.upper.z()-geometry.volume_origin_z)/pitch;
  if(!std::isfinite(level) || std::abs(level-std::round(level))>1e-9) return false;
  const Vector3 size=b.upper-b.lower;
  return std::any_of(boxes.begin(),boxes.end(),[&](const Box& other) {
    const auto& d=other.dimensions_wdh;
    return other.id!=pose.box_id &&
        ((size.x()>=d.x()+pitch && size.y()>=d.y()+pitch) ||
         (size.x()>=d.y()+pitch && size.y()>=d.x()+pitch));
  });
}
inline SelectionKey selection_key(const Selection& s,double floor=0.,bool base=false) {
  const auto& p=s.first.placement;
  if (!std::isfinite(s.first_motion_proxy_m)) throw std::invalid_argument("INVALID_MOTION_PROXY");
  const double first_volume=(p.envelope.upper-p.envelope.lower).prod();
  return {-score_bin(s.predicted_volume_m3,1e-7),p.envelope.lower.z()<=floor+1e-10,
          base ? -score_bin(first_volume,1e-7) : 0,-score_bin(s.exposed_support_proxy_m2,1e-6),
          score_bin(s.peak_z_container,1e-9),score_bin(s.entrance_volume_m3,1e-7),
          s.first_motion_proxy_m,p.box_id,p.directed_yaw_deg,
          score_bin(p.envelope.lower.x(),1e-9),score_bin(p.envelope.lower.y(),1e-9)};
}
}
