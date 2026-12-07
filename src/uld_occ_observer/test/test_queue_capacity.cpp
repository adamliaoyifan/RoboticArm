#include "uld_occ_observer/observation_ingress.hpp"
#include "uld_occ_observer/observation_worker.hpp"
#include <future>
#include <iostream>
#include <stdexcept>
using namespace uld_occ_observer;
void require(bool value) { if (!value) throw std::runtime_error("queue contract failed"); }
int main() {
  GeometryDescriptor geometry{"geometry", "artifact", 1., 1., 0., 1., {}};
  ObservationStore store(geometry, .1, {}, "ros", "configuration");
  for (auto invalid : {0u, 65u}) {
    bool ingress_rejected = false, worker_rejected = false;
    try { ObservationIngress queue(invalid); } catch (const std::invalid_argument&) { ingress_rejected = true; }
    try { ObservationWorker worker(store, {}, invalid); } catch (const std::invalid_argument&) { worker_rejected = true; }
    require(ingress_rejected && worker_rejected);
  }
  for (auto capacity : {1u, 2u, 8u, 64u}) {
    ObservationIngress queue(capacity);
    for (unsigned i=0; i<capacity; ++i)
      require(queue.try_admit({"sensor", std::to_string(i), 1, {}}).accepted);
    const auto refused = queue.try_admit({"sensor", "overflow", 1, {}});
    require(!refused.accepted && refused.status == "QUEUE_FULL" && refused.observation_id == "overflow");
    for (unsigned i=0; i<capacity; ++i) require(queue.try_pop()->observation_id == std::to_string(i));
    std::promise<void> entered, release;
    auto released = release.get_future().share();
    ObservationWorker worker(store, {}, capacity);
    require(worker.enqueue({}, [&](auto) { entered.set_value(); released.wait(); }));
    entered.get_future().wait();
    bool accepted = true;
    for (unsigned i=0; i<capacity; ++i) accepted &= worker.enqueue({}, [](auto) {});
    const bool overflow = worker.enqueue({}, [](auto) {});
    const auto waiting = worker.diagnostics().waiting;
    release.set_value(); // Always release before asserting, so destruction cannot hang.
    require(accepted && !overflow && waiting == capacity);
  }
  std::cout << "capacities=1,2,8,64; invalid=0,65; admission/FIFO/backpressure passed\n";
}
