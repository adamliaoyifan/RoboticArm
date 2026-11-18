# Original20261117 candidate diagnosis with receipted source recovery

This new offline analysis uses original raw CDR/map/execution evidence and2187 recovered build-source files, each byte-hashed against the original build receipt. Input symlinks and the newly generated archive identity are recorded in `../canonical_reconstructed_replay_identity.json`; individual recovery origins are in `../canonical_recovered_build_sources.json`. The absent original runtime archive remains absent and no historical result was rewritten. Build-source recovery alone does not prove historical process loading identity. Deterministic replay independently matches all3 actual ordered candidate prefixes, pool cardinalities, selected poses, request/plan/execution identities and measured-grasp digests. The independently identified judge copy consumes the actual recorded collision policy (.02m XY,0m Z), unlike the original diagnostic's incorrect .05/.05 defaults.

## What happened to floor candidates

| Box | Enumerated nominal candidates | Nominal feasible pool | Distinct attempted identities | Attempted floor / upper | Adopted layer | Feasible floor still unattempted |
|---|---:|---:|---:|---:|---|---:|
|1|17064|10972|5|5 /0|floor|10967|
|2|16812|4602|7|7 /0|floor|4051|
|3|16812|2018|5|4 /1|upper|814|

Candidate and branch counts are separate. Third box has818 nominal-floor candidates and1200 upper candidates. Four floor identities reach measured-grasp release-envelope admission and are rejected; the next attempted identity is upper and succeeds. Recorded branch reasons:8 hull refusals,6 occupied-volume refusals,1 accepted. The remaining814 floor candidates were generated and retained in the complete pool, but were not attempted before adoption. They cannot be reported unreachable, absent or floor-full.

Offline replay with the *actually selected final grasp only* refuses all818 floor options:519 release-enclosure outside hull and299 release-enclosure occupied-volume overlap. This explains why simply moving that same chosen grasp to another nominal floor location would not work under the frozen admission rules. It neither tests other directed contacts nor certifies any robot route. The complete pool and preferred-prefix composition are therefore relevant optimization targets; no successful alternative floor route has been demonstrated.

First box also sees a full nominal pool rather than only its eventual central position. Four initial deep directed candidate identities encounter16 measured-grasp hull-envelope refusals, then the central candidate is adopted. This directly refutes a claim that central placement proves deep candidates were never generated. Native IK/path records exist for the successful candidate and branch alternatives; unattempted candidate reachability remains unknown.

No safety margin was reduced. Recorded .02/0 obstacle clearance is separate from the .05m release gap, measured geometry,5deg yaw uncertainty and10% dimension-growth uncertainty. The diagnosis uses each run's own receipt-matched kernel. Images show nominal settled/release predictions and the original O occupancy/unknown map, not a claimed observation or injected free space.

## Timing

See `../root_timing_analysis/REPORT.md` and `../canonical_timing_rejudgment.json`. The original third carry is231.788s planned, versus.223s of timing computation; post-place view adds68.351s planned. Missing original host event timestamps/RTF remain explicit. `statistics.json` includes host interval union accounting and independent ROS-stage intervals. No live run, policy change or success-rate inference was performed.

## Inputs and outputs

`source_binding.json`, `replay_dependencies.json`, `statistics.json`, per-box trace/candidate/admission/floor-sweep JSON, source volume NPZ and per-box PNGs preserve the inspectable evidence. Recorded rejection branches are distinct from deterministic nominal replay rejects. Unknown historical stages and untried branches are never silently filled by replay.

All31 actually consumed custom message/service/action declarations and transitive fields were additionally compared against the receipted sources; normalized wire declarations match current generated types for every file. See `../canonical_replay_wire_identity.json`. The original14-file proof remains the narrower prepare/execute timing decode proof; it was not silently broadened.
