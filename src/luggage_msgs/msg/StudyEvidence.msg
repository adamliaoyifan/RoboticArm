# Issued only by the server's observed-box adapter. Distinct provenance for
# archived source, restored map and live acquisition.
string operator_id
uint64 box_sequence
string target_label
string instance_id
uint64 generation
string source_sha256
uint64 source_revision
string restored_owner
string restored_epoch
uint64 restored_revision
string restored_sha256
string live_stream
luggage_msgs/CargoMapQueryGridV2 grid
geometry_msgs/Transform world_from_container
string scene_sha256
string calibration_sha256
string model_sha256
string config_sha256
string initial_observation_id
string initial_domain_sha256
int64 initial_stamp_ns
int64 start_state_stamp_ns
float64[6] start_joints
