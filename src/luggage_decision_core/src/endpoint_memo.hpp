#pragma once
#include "luggage_decision_core/joint_planner.hpp"
#include <cstring>
#include <tuple>

namespace luggage_decision_core {
// One table per decide(). The phase identity distinguishes placed scenes
// even when their allocations reuse the same address and base generation.
class EndpointMemo {
 public:
  explicit EndpointMemo(DeadlineOwner& deadline):deadline_(deadline) {}

  // The ordered fallback is a pure function of the scene bounds, leg,
  // previous and start. Preserve all 16 matrix entries and raw winding.
  using Bits=std::array<std::uint64_t,16+6+6+1>;
  using Key=std::tuple<std::string,std::size_t,std::size_t,std::string,bool,Bits>;
  static Key key(const std::string& identity,std::size_t generation,std::size_t leg,
                 const EndpointProbe& probe,
                 const Joints& start,double margin,bool precise) {
    Bits bits;
    static_assert(sizeof(double)==sizeof(bits[0]));
    std::memcpy(bits.data(),probe.target.matrix().data(),16*sizeof(double));
    std::memcpy(bits.data()+16,probe.seed.data(),6*sizeof(double));
    std::memcpy(bits.data()+22,start.data(),6*sizeof(double));
    std::memcpy(bits.data()+28,&margin,sizeof(double));
    return {identity,generation,leg,probe.endpoint,precise,bits};
  }
  const EndpointProbe* find(const Key& key) const {
    const auto it=entries_.find(key);
    return it==entries_.end() ? nullptr : &it->second.probe;
  }
  void remember(Key key,const EndpointProbe& probe,const std::function<bool()>& more) {
    if(probe.reason=="ENDPOINT_DEADLINE" || !more()) return;
    entries_.try_emplace(std::move(key),deadline_,probe);
  }

 private:
  struct Entry {
    MemoryReservation storage;
    EndpointProbe probe;
    Entry(DeadlineOwner& owner,const EndpointProbe& value)
        // Include the map node, phase digest and endpoint/reason strings.
        : storage(owner,sizeof(Key)+sizeof(Entry)+256+value.seeds.size()*sizeof(Joints)),probe(value) {}
  };
  DeadlineOwner& deadline_;
  std::map<Key,Entry> entries_;
};

// A hit copies the complete probe and reports zero actual IK calls.
std::size_t probe_endpoint(const SceneOwner&,std::size_t leg,const Joints& start,
                           const std::function<bool()>& more,double margin,bool adaptive,
                           EndpointMemo*,EndpointProbe&);
}  // namespace luggage_decision_core
