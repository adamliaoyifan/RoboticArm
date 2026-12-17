# Same-box study capture

Use the G7 verification procedure with localhost domain 171. Load this tree's
ROS install and include `src/luggage_planning/scripts` on the Python path.
The terminal adapter takes a static prescan and a separate PrepareStudy client.
Call `spin_once` while the operator selects a face. A loss revokes the entire
selection. Open a new arrival with `begin` after reloading.

The sensor proxy requires one measured box inside the ROI on each consecutive
YOLO frame. Both adjacent and first-frame IoU must reach 0.5. A gap above one
second, a repeated stamp or a dropped sequence invalidates the track. Identical
replacements without a visible gap cannot be distinguished.

The local J probe supplies synthetic optical inputs, joints, simulated time and
the C fixture's map. It runs the detector, both suction services and the session
against a counting service. Run `bash replay.sh capture` from live evidence to
compare decoded CDR fields and inject a 1 mm width error. CDR padding can differ
across serializations. The probe uses 200 ms sensor intervals. Its elapsed wall
times cannot qualify a 5 Hz performance campaign. The perf phase reports raw
live timings and exits 2 until paired measurements are available. Operator
review and field-profile integration remain separate.
