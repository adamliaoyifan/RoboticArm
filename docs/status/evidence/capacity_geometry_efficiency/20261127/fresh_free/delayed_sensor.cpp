// Read-only qualification experiment linked to the unchanged frozen G7 core.
#include "uld_occ_observer/observer.hpp"
#include <iostream>
using namespace uld_occ_observer;

OpticalObservation frame(const char* sensor, const char* id, std::int64_t stamp,
                         Vec3 origin, Vec3 point) {
  OpticalObservation value;
  value.identity = {sensor, id, "sensor_frame", "ros", "geometry", 1, stamp};
  value.uld_from_optical.stamp_ns = stamp;
  value.uld_from_optical.translation = origin;
  value.lidar_xyz = true;
  value.points_m = {point};
  return value;
}

int main() {
  ObservationStore store({"geometry", "artifact", 1., 1., 0., 1., {}}, .1, {}, "ros", "configuration");
  const auto first = store.integrate(frame("camera", "new-baseline", 1000, {0,0,0}, {0,0,.8}));
  const auto baseline = store.snapshot();
  const auto cell = *store.domain()->index_of({0,.2,.5});
  const auto old = store.integrate(frame("lidar", "delayed-old", 950, {-.4,.2,.5}, {.8,0,0}));
  const auto latest = store.integrate(frame("camera", "new-final", 1100, {0,0,0}, {0,0,.8}));
  const auto final = store.snapshot();
  const auto before = baseline->cell(cell), after = final->cell(cell);
  const auto same_sensor = store.integrate(frame("camera", "same-sensor-old", 950, {0,0,0}, {0,0,.8}));
  const bool reproduced = first.status == "INTEGRATED" && old.status == "INTEGRATED"
      && latest.status == "INTEGRATED" && !before.known && after.known && !after.value.occupied
      && !after.value.declared_free && !after.value.structural && !after.value.verified_empty
      && baseline->identity().last_integrated_stamp_ns == 1000
      && final->identity().last_integrated_stamp_ns == 1100
      && same_sensor.status == "OUT_OF_ORDER";
  std::cout << "{\"reproduced\":" << (reproduced ? "true" : "false")
      << ",\"settled_stamp_ns\":1000,\"baseline_observed_revision\":" << baseline->identity().observed_revision
      << ",\"final_observed_revision\":" << final->identity().observed_revision
      << ",\"baseline_max_stamp\":" << baseline->identity().last_integrated_stamp_ns
      << ",\"final_max_stamp\":" << final->identity().last_integrated_stamp_ns
      << ",\"delayed_frame_stamp\":" << old.input_stamp_ns
      << ",\"delayed_frame_status\":\"" << old.status
      << "\",\"same_sensor_old_status\":\"" << same_sensor.status
      << "\",\"cell_unknown_to_sensor_free\":" << (!before.known && after.known && !after.value.occupied ? "true" : "false")
      << ",\"core_only\":true,\"new_native_rpcs\":0,\"gazebo_starts\":0}\n";
  return reproduced ? 0 : 1;
}
