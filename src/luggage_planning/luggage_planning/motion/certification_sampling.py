"""Temporal sampling bound shared by native certification and revalidation.

This is a safety/validation policy, not the Gazebo physics step or a search
budget. Keep the existing 10 ms bound unchanged when retiring legacy planners.
Controller interpolation and exact original knots remain owned by
motion.moveit_state_validity; this module has no solver or ROS dependencies.
"""

MAX_CERT_SAMPLE_DT_NS = 10_000_000
