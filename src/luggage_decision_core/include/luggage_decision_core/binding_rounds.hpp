#pragma once
#include "luggage_decision_core/placement.hpp"
#include <algorithm>
#include <stdexcept>
#include <utility>

namespace luggage_decision_core {
struct RankedBinding {
  std::size_t box_index;
  double predicted_volume_m3;
  Binding binding;
  std::size_t gap_slot=0;
};
using BindingRound = std::vector<RankedBinding>;

inline bool identical_motion(const Box& a,const Binding& x,const Box& b,const Binding& y) {
  const auto& u=x.contact;
  const auto& v=y.contact;
  return a.id!=b.id && !a.pickup_object_id.empty() && a.pickup_object_id==b.pickup_object_id &&
         x.placement.box_id==a.id && y.placement.box_id==b.id &&
         a.dimensions_wdh==b.dimensions_wdh && a.world_from_pick_box.matrix()==b.world_from_pick_box.matrix() &&
         x.placement.container_from_box.matrix()==y.placement.container_from_box.matrix() &&
         x.world_from_pick_tool.matrix()==y.world_from_pick_tool.matrix() &&
         x.world_from_release_tool.matrix()==y.world_from_release_tool.matrix() &&
         x.release_gap_m==y.release_gap_m &&
         u.box_from_tool.matrix()==v.box_from_tool.matrix() && u.offset_box_m==v.offset_box_m &&
         u.contact_point_tool_m==v.contact_point_tool_m && u.collision_dimensions_wdh==v.collision_dimensions_wdh &&
         u.tool_from_collision_box.matrix()==v.tool_from_collision_box.matrix();
}
inline std::vector<BindingRound> binding_rounds(
    const SceneGeometry& geometry, std::vector<Box> boxes,
    const std::vector<Selection>& selections, const std::function<bool()>& more,
    const VerticalPolicy& policy = {}) {
  // bind_grasps copies surviving contacts into Bindings in filtered order.
  // Stamp a request-local copy so duplicate contacts retain distinct identities.
  for (auto& box : boxes)
    for (std::size_t i=0;i<box.contacts.size();++i) box.contacts[i].contact_index=i;
  struct Entry {
    std::size_t box_index;
    double predicted_volume_m3;
    // Bindings per candidate release gap; a single entry in legacy mode.
    std::vector<std::vector<Binding>> by_gap;
  };
  std::vector<Entry> entries;
  std::vector<const Placement*> seen;
  const std::size_t contacts_per_box=SearchConfig{}.contacts_per_box;
  for (const auto& selection : selections) {
    if (!more()) break;
    const auto& placement=selection.first.placement;
    if (std::any_of(seen.begin(),seen.end(),[&](const Placement* prior) {
          return prior->box_id==placement.box_id &&
                 prior->container_from_box.matrix()==placement.container_from_box.matrix();
        })) continue;
    seen.push_back(&placement);
    const auto box=std::find_if(boxes.begin(),boxes.end(),[&](const Box& item) {
      return item.id==placement.box_id;
    });
    if (box==boxes.end()) throw std::logic_error("SELECTED_BOX_NOT_VISIBLE");
    const auto index=static_cast<std::size_t>(box-boxes.begin());
    Entry entry{index,selection.predicted_volume_m3,{}};
    if (policy.adaptive && !placement.admissible_gaps_m.empty()) {
      for (double gap : placement.admissible_gaps_m)
        entry.by_gap.push_back(bind_grasps(geometry,*box,placement,contacts_per_box,gap));
    } else {
      entry.by_gap.push_back(bind_grasps(geometry,*box,placement,contacts_per_box));
    }
    entries.push_back(std::move(entry));
  }
  // Round c extends to contact rank c. Within a round the gap slot rotates per
  // placement so every candidate gap gets early attempts and the compatible
  // 50 mm gap cannot consume the whole budget.
  std::vector<BindingRound> rounds;
  std::size_t max_slots=1;
  for (const auto& entry : entries)
    max_slots=std::max(max_slots,entry.by_gap.size());
  for (std::size_t c=0;c<contacts_per_box;++c) {
    BindingRound round;
    for (std::size_t slot=0;slot<max_slots;++slot)
      for (std::size_t p=0;p<entries.size();++p) {
        auto& entry=entries[p];
        if (slot>=entry.by_gap.size()) continue;
        const auto& bindings=entry.by_gap[(slot+p)%entry.by_gap.size()];
        if (c>=bindings.size()) continue;
        round.push_back({entry.box_index,entry.predicted_volume_m3,bindings[c],slot});
      }
    if (round.empty()) break;
    rounds.push_back(std::move(round));
  }
  return rounds;
}
}
