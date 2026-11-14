# Optional geometric pickup-support contract, world-rooted private scene only.
# Empty support_object_id disables it. This is never a global ACM permission.
# The native checker must also bind the actual conservative attached BOX and
# validate the nominal footprint/nonpenetration at every departure sample.
string support_object_id
float64[3] nominal_dimensions_wdh
# Fixed transform mapping nominal box coordinates into suction_contact_frame.
geometry_msgs/Pose tool_from_nominal_box
geometry_msgs/Pose world_from_start_tool
geometry_msgs/Pose world_from_finish_tool
