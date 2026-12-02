uint64 epoch
uint64 map_revision
uint64 observed_revision
int64 last_integrated_stamp_ns
string geometry_hash
string config_digest
string clock_domain
# Initial-condition provenance; independent of sensor counter/acquisition time.
string initialization_id
string declared_by
int64 initialization_stamp_ns
# Empty when no independent empty-region authorization is active.
string verified_empty_sha256
