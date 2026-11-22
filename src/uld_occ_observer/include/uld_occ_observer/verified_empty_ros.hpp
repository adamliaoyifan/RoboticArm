#pragma once
#include "uld_occ_observer/verified_empty.hpp"
#include "uld_occ_observer/msg/verified_empty_region.hpp"

namespace uld_occ_observer {
inline VerifiedEmptyRegion verification_from_message(const msg::VerifiedEmptyRegion& m) {
  if (m.schema_version != 1 || m.frame_id != "container_link" || m.length_unit != "m")
    throw Error("VERIFICATION_SCHEMA_MISMATCH");
  return {m.verification_id, m.container_instance_id, m.geometry_hash, m.structure_model_sha256,
      m.scene_revision, m.calibration_sha256, m.source_sha256, m.verified_by,
      m.source_kind, m.clock_domain, m.acquired_stamp_ns, m.expires_stamp_ns,
      {m.begin_container[0],m.begin_container[1],m.begin_container[2]},
      {m.end_container[0],m.end_container[1],m.end_container[2]},m.uncertainty_m};
}
}
