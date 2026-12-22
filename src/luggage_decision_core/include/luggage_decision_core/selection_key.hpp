#pragma once
#include "luggage_decision_core/placement.hpp"
#include "luggage_decision_core/release_edge_risk.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <tuple>

namespace luggage_decision_core {
inline int64_t score_bin(double value, double quantum) {
  const long double rounded=std::round(static_cast<long double>(value)/quantum);
  if (!std::isfinite(rounded) || rounded <= -0x1p63L ||
      rounded >= 0x1p63L)
    throw std::invalid_argument("INVALID_SELECTION_SCORE");
  return static_cast<int64_t>(rounded);
}
inline bool potential_base(const SceneGeometry& geometry,const Placement& pose,const std::vector<Box>& boxes) {
  if (!(geometry.surface_pitch_m>0.)) return false;
  const auto b=complete_top_cells(geometry,pose.envelope);
  const Vector3 size=b.upper-b.lower;
  return std::any_of(boxes.begin(),boxes.end(),[&](const Box& other) {
    const auto& d=other.dimensions_wdh;
    return other.id!=pose.box_id &&
        ((size.x()+1e-12>=d.x() && size.y()+1e-12>=d.y()) ||
         (size.x()+1e-12>=d.y() && size.y()+1e-12>=d.x()));
  });
}
inline auto selection_key(const Selection& s,double floor=0.,bool base=false,
                                  bool raised_entrance=false, bool prefer_support=false,
                                  double remaining=0., int64_t release_edge_cells=0,
                                  bool pocket=false,bool deep_first=true,bool low_support_margin=false) {
  const auto& p=s.first.placement;
  const double tool_x=(p.container_from_box.linear()*s.first.contact.box_from_tool.linear())(0,0);
  const double first_volume=(p.envelope.upper-p.envelope.lower).prod();
  return std::make_tuple(-score_bin(s.predicted_volume_m3,1e-7),
          deep_first && prefer_support ? score_bin(p.envelope.lower.z(),1e-9) : 0,
          raised_entrance,p.envelope.lower.z()<=floor+1e-10,
          base ? -score_bin(first_volume,1e-7) : 0,
          low_support_margin,
          -score_bin(s.exposed_support_proxy_m2,1e-6),
          score_bin(s.peak_z_container,1e-9),
          deep_first ? -score_bin(p.container_from_box.translation().x(),1e-9) : 0,
          deep_first && !pocket,
          prefer_support ? -score_bin(p.support_ratio*(1.+remaining),1e-6) : 0,
          prefer_support ? -score_bin(p.support_ratio,1e-6) : 0,
          release_edge_cells,
          score_bin(s.entrance_volume_m3,1e-7),
          score_bin(s.first_motion_proxy_m,1e-9),p.box_id,score_bin(tool_x,1e-9),p.directed_yaw_deg,
          (deep_first ? -1 : 1)*score_bin(p.envelope.lower.x(),1e-9),score_bin(p.envelope.lower.y(),1e-9));
}
using SelectionKey = decltype(selection_key(Selection{}));
}
