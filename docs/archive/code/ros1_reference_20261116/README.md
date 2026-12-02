# Retired ROS1 reference implementations

Archived from the active source tree under the user's cleanup authorization on
2026-11-16, based on revision `cb3513fd` plus the recorded working tree.
These files are historical reference, outside the ROS2 build and production route.
Python sources use `.py.txt` to prevent discovery as executable modules or tests.
Their bytes are unchanged. `manifest.json` records each original path, archive
path, byte count and SHA256; verify these before using an archive for research.

The archive contains 12 perception scripts, the ROS1 placement planner and
`bin_packer_node.py`, plus their dedicated `InspectContainer`, `VerifyPlacedBox`
and `GetNextSlot` service definitions. The service definitions have been removed
from active rosidl generation. The ROS2 packing replay algorithms remain active.

This is not an alternative packing entry point. Current production orchestration
is `PrepareJointOperationV2` → `ExecuteJointOperationV2`. Historical interface
names in old reports are evidence, not supported ROS endpoints.
