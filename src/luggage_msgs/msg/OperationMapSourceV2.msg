# Original immutable planning source, independently retained by prepare owner.
# No current-scene/path permission is implied by this provenance.
bool bound
# observer or grid_g; epoch is lossless only together with this producer.
string producer
string scene_revision
string geometry_hash
# O positive uint64 decimal; G full normalized 32-hex UUID, never numeric.
# Requires coordinated rebuild; archived uint64 CDRs use their frozen reader.
string epoch
uint64 map_revision
uint64 observed_revision
int64 last_integrated_stamp_ns
string config_digest
string clock_domain
uint64 validity_generation
string content_sha256
string initialization_id
string declared_by
int64 initialization_stamp_ns
string verified_empty_sha256
