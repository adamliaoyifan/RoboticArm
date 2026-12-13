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
};
using BindingRound = std::vector<RankedBinding>;

inline std::vector<BindingRound> binding_rounds(
    const SceneGeometry& geometry, const std::vector<Box>& boxes,
    const std::vector<Selection>& selections, const std::function<bool()>& more) {
  std::vector<BindingRound> rounds;
  std::vector<const Placement*> seen;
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
    auto bindings=bind_grasps(geometry,*box,placement,SearchConfig{}.contacts_per_box);
    if (rounds.size()<bindings.size()) rounds.resize(bindings.size());
    for (std::size_t i=0;i<bindings.size();++i)
      rounds[i].push_back({index,selection.predicted_volume_m3,std::move(bindings[i])});
  }
  return rounds;
}
}
