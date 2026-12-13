#pragma once
#include "luggage_decision_core/types.hpp"
#include <algorithm>
#include <cmath>

namespace luggage_decision_core {
using BranchLayer=std::vector<Joints>;

inline double raw_travel(const Joints& a,const Joints& b) {
  double cost=0.;
  for(std::size_t j=0;j<6;++j) cost+=std::abs(a[j]-b[j]);
  return cost;
}

inline BranchLayer continuous_branches(const Joints& start,const std::vector<BranchLayer>& layers,
                                       const std::function<bool(const Joints&,const Joints&)>& connects,
                                       const std::function<bool()>& more) {
  struct Label { double cost; BranchLayer path; };
  std::vector<Label> frontier{{0.,{start}}};
  for(const auto& layer:layers) {
    std::vector<Label> next;
    for(const auto& q:layer) {
      Label best{INFINITY,{}};
      for(const auto& parent:frontier) {
        if(!more()) return {};
        const auto& from=parent.path.back();
        const double cost=parent.cost+raw_travel(from,q);
        if(cost<best.cost && connects(from,q)) best={cost,parent.path};
      }
      if(best.path.empty()) continue;
      best.path.push_back(q);
      next.push_back(std::move(best));
    }
    if(next.empty()) return {};
    frontier=std::move(next);
  }
  const auto best=std::min_element(frontier.begin(),frontier.end(),
      [](const Label& a,const Label& b){return a.cost<b.cost;});
  return best->path;
}
}
