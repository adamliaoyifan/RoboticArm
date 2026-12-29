#include "uld_occ_observer/observer.hpp"
#include "uld_occ_observer/checkpoint_io.hpp"
#include "uld_occ_observer/verification_history_file.hpp"
#include "uld_occ_observer/snapshot_repository.hpp"
#include <cstdio>
#include <filesystem>
#include <functional>
#include <iostream>
#include <unistd.h>

using namespace uld_occ_observer;
int main() {
  int failures = 0;
  auto check = [&](bool ok, const char* name) {
    if (!ok) { std::cerr << "FAIL " << name << '\n'; ++failures; }
  };
  auto refuses = [&](const std::function<void()>& fn, const std::string& reason) {
    try { fn(); check(false, reason.c_str()); }
    catch (const Error& e) { check(e.what() == reason, e.what()); }
  };
  GeometryDescriptor geometry{"geometry", "artifact", 1., 1., 0., 1., {}};
  StructuralOccupancy structure{std::string(64,'a'), "synthetic-container", {{4,4,4}},
                                "fixture-scene", std::string(64,'b')};
  ObservationStore store(geometry, .1, {}, "ros", "config", false, structure);
  VerifiedEmptyRegion record{"survey1", "synthetic-container", "geometry", std::string(64,'a'),
      "fixture-scene", std::string(64,'b'), std::string(64,'c'), "fixture-surveyor", "survey", "ros",
      100, 1000, {-.5,-.5,0.}, {.5,.5,1.}, 0.};
  refuses([&]{ store.apply_verified_empty(1, record, 200); }, "VERIFICATION_REQUIRES_OBSERVED_SESSION");
  OpticalObservation observation;
  observation.identity = {"lidar", "one-ray", "lidar", "ros", "geometry", 1, 100};
  observation.lidar_xyz = true;
  observation.uld_from_optical.translation = {-.45, -.05, .45};
  observation.uld_from_optical.stamp_ns = 100;
  observation.points_m = {{.9,0.,0.}};
  check(store.integrate(observation).status == "INTEGRATED", "survey session has actual sensor evidence");
  const auto sensor_before = store.snapshot();
  const auto occupied_before = sensor_before->cell({9,4,4});
  check(occupied_before.value.occupied, "actual occupied control");
  refuses([&]{ store.apply_verified_empty(1, record, 99); }, "VERIFICATION_NOT_CURRENT");
  refuses([&]{ store.apply_verified_empty(1, record, 1000); }, "VERIFICATION_NOT_CURRENT");
  auto invalid = record;
  invalid.verified_by.clear();
  refuses([&]{ store.apply_verified_empty(1, invalid, 200); }, "INVALID_VERIFICATION_IDENTITY");
  for (auto field : {&VerifiedEmptyRegion::geometry_hash, &VerifiedEmptyRegion::structure_model_sha256,
                     &VerifiedEmptyRegion::scene_revision, &VerifiedEmptyRegion::source_sha256}) {
    invalid = record;
    invalid.*field = "invalid";
    refuses([&]{ store.apply_verified_empty(1, invalid, 200); }, "VERIFICATION_MODEL_MISMATCH");
  }
  check(store.verification_history().empty() &&
        store.snapshot()->identity().map_revision == sensor_before->identity().map_revision,
        "refusals neither grant nor consume authority");
  const auto applied = store.apply_verified_empty(1, record, 200);
  check(!applied.verified_empty_sha256.empty(), "explicit authority identity");
  auto snapshot = store.snapshot(200);
  check(snapshot->cell({5,5,5}).value.verified_empty, "unknown region authorized");
  check(snapshot->cell({9,4,4}).value.occupied && !snapshot->cell({9,4,4}).value.verified_empty,
        "sensor occupied preserved");
  check(snapshot->cell({4,4,4}).value.structural, "structure wins over verified empty");
  check(snapshot->identity().observed_revision == sensor_before->identity().observed_revision,
        "authorization does not fabricate observation");
  check(store.apply_verified_empty(1, record, 201).map_revision == applied.map_revision, "idempotent application");
  auto wrong = record; wrong.source_sha256 = std::string(64, 'd');
  refuses([&]{ store.apply_verified_empty(1, wrong, 200); }, "VERIFICATION_ID_CONFLICT");
  wrong = record; wrong.container_instance_id = "other";
  refuses([&]{ store.apply_verified_empty(1, wrong, 200); }, "VERIFICATION_MODEL_MISMATCH");
  wrong = record; wrong.calibration_sha256 = std::string(64, 'd');
  refuses([&]{ store.apply_verified_empty(1, wrong, 200); }, "VERIFICATION_MODEL_MISMATCH");
  wrong = record; wrong.source_kind = "operator_only";
  refuses([&]{ store.apply_verified_empty(1, wrong, 200); }, "VERIFICATION_SCAN_SOURCE_REQUIRED");
  refuses([&]{ store.apply_verified_empty(2, record, 200); }, "EPOCH_MISMATCH");
  refuses([&]{ store.snapshot(); }, "VERIFICATION_QUERY_TIME_REQUIRED");
  Vec3 begin{0.,0.,.5}, end{.1,.1,.6};
  const auto invalidated = store.invalidate_verified_empty(1, "released_cargo", &begin, &end);
  check(invalidated.map_revision > applied.map_revision &&
        invalidated.verified_empty_sha256 != applied.verified_empty_sha256, "partial invalidation changes identity");
  check(!store.snapshot(202)->cell({5,5,5}).known, "released volume becomes unknown");
  check(store.snapshot(202)->cell({2,2,2}).value.verified_empty, "unaffected verification retained");
  store.apply_verified_empty(1, record, 203);
  check(!store.snapshot(203)->cell({5,5,5}).known, "replay cannot renew invalidated cells");
  auto checkpoint = store.checkpoint();
  const auto temp = std::filesystem::temp_directory_path();
  const auto path = (temp / ("p1p3-verified-checkpoint-"+std::to_string(getpid()))).string();
  write_checkpoint(checkpoint, path);
  auto loaded = read_checkpoint(path);
  ObservationStore restored(geometry, .1, {}, "ros", "config", false, structure);
  restored.restore(loaded, 1);
  check(!restored.snapshot()->cell({2,2,2}).known, "restart does not restore prior authority");
  check(restored.verification_history().size() == 1, "restart retains auditable replay tombstone");
  refuses([&]{ restored.apply_verified_empty(2, record, 204); }, "VERIFICATION_NO_LONGER_ACTIVE");
  SnapshotRepository expiry_repository(store);
  const auto expired_lease = expiry_repository.acquire([] { return 1000; }, 1000);
  check(expired_lease.identity.verified_empty_sha256.empty(), "clock-sampled lease expires authority at read time");
  check(!expiry_repository.get(expired_lease.handle)->cell({2,2,2}).known, "expired inferred free absent from lease");
  expiry_repository.release(expired_lease.handle);
  check(store.snapshot(1000)->identity().verified_empty_sha256.empty(), "expiry removes authority identity");
  check(!store.snapshot(1000)->cell({2,2,2}).known, "expiry removes inferred free only");
  check(store.snapshot(1000)->cell({9,4,4}).value.occupied, "expiry preserves sensor hit");
  wrong = record; wrong.verification_id = "eroded"; wrong.uncertainty_m = .11;
  store.apply_verified_empty(1, wrong, 300);
  snapshot = store.snapshot(300);
  check(!snapshot->cell({1,1,1}).known && snapshot->cell({2,2,2}).value.verified_empty,
        "uncertainty erodes complete-cell authority");
  store.invalidate_verified_empty(1, "disturbance");
  check(!store.snapshot()->cell({2,2,2}).known, "disturbance revokes all verification");
  check(store.snapshot()->cell({4,4,4}).value.structural, "disturbance retains structure");

  ObservationStore rollback(geometry, .1, {}, "ros", "config", false, structure);
  check(rollback.integrate(observation).status == "INTEGRATED", "rollback sensor session");
  rollback.apply_verified_empty(1, record, 200);
  check(rollback.snapshot(200)->cell({5,5,5}).value.verified_empty, "prior active before rollback");
  auto hit = observation;
  hit.identity.observation_id = "counter-evidence";
  hit.identity.stamp_ns = hit.uld_from_optical.stamp_ns = 201;
  hit.uld_from_optical.translation = {-.45, .15, .65};
  hit.points_m = {{.6,0.,0.}};
  check(rollback.snapshot(200)->cell({6,6,6}).value.verified_empty, "future hit starts verified free");
  check(rollback.integrate(hit).status == "INTEGRATED", "counter-evidence integrated");
  const auto updated = rollback.snapshot(201);
  check(updated->cell({6,6,6}).value.occupied && !updated->cell({6,6,6}).value.verified_empty &&
        updated->cell({5,5,5}).value.verified_empty, "new hit overrides only observed prior cells");
  Vec3 low{.21,.21,.71}, high{.29,.29,.79};
  rollback.invalidate_verified_empty(1, "disturbance", &low, &high);
  const auto disturbed = rollback.snapshot(202);
  check(!disturbed->cell({7,7,7}).known && disturbed->cell({5,5,5}).value.verified_empty &&
        disturbed->cell({6,6,6}).value.occupied, "local disturbance preserves other cells");
  const auto withdrawn = rollback.snapshot(99);
  check(withdrawn->identity().verified_empty_sha256.empty() && !withdrawn->cell({5,5,5}).known &&
        withdrawn->cell({6,6,6}).value.occupied, "rollback before acquisition withdraws only prior");
  refuses([&]{ rollback.apply_verified_empty(1, record, 201); }, "VERIFICATION_NO_LONGER_ACTIVE");
  check(!rollback.snapshot(201)->cell({5,5,5}).known, "clock recovery cannot restore revoked cells");

  if (!failures) std::remove(path.c_str());
  const auto history_path = (temp / ("observer-verification-history-"+std::to_string(getpid())+".yaml")).string();
  {
    VerificationHistoryFile journal(history_path);
    refuses([&]{ VerificationHistoryFile duplicate(history_path); }, "VERIFICATION_HISTORY_ALREADY_OWNED");
    check(journal.read().empty(), "new durable ledger starts empty");
    journal.write({record});
    check(journal.read().size() == 1, "durable ledger round trip");
    ObservationStore restarted(geometry, .1, {}, "ros", "config", false, structure);
    restarted.bind_verification_history(journal.read(), [&](const auto& rows){ journal.write(rows); });
    refuses([&]{ restarted.snapshot(); }, "NO_DATA");
    check(restarted.integrate(observation).status == "INTEGRATED", "restart observes independently");
    check(restarted.snapshot()->identity().verified_empty_sha256.empty(), "restart has tombstones not free authority");
    refuses([&]{ restarted.apply_verified_empty(1, record, 200); }, "VERIFICATION_NO_LONGER_ACTIVE");
  }
  ::unlink(history_path.c_str()); ::unlink((history_path+".lock").c_str());
  ObservationStore disk_failure(geometry, .1, {}, "ros", "config", false, structure);
  disk_failure.bind_verification_history({}, [](const auto&){ throw Error("CONTROL_DISK_FAILURE"); });
  check(disk_failure.integrate(observation).status == "INTEGRATED", "disk failure control observes");
  refuses([&]{ disk_failure.apply_verified_empty(1, record, 200); }, "CONTROL_DISK_FAILURE");
  check(disk_failure.snapshot()->identity().verified_empty_sha256.empty() &&
      disk_failure.verification_history().empty(), "failed durable write changes neither authority nor history");
  std::cout << "verified-empty failures=" << failures << '\n';
  return failures ? 1 : 0;
}
