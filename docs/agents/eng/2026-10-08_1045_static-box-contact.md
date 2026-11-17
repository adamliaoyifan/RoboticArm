# 2026-10-08 -- Static-box contact during the short transit (one non-scored run)

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

Decision: `docs/agents/reviews/2026-10-08_1004_st09-static-payload-contact-priority.md`.
Worktree `/tmp/elfin-st09-converge-i`, commits `cb650c2` (capture), `cfb4d80`
(pose poll and stamp parse), `84bda2f` (model pose, not the visual entity).
Evidence: `docs/status/evidence/two_box_confirm/2026-10-08_contact_capture03/`
(`contact_tracking/`, `collision_models/`, `follow_trace.jsonl`,
`contact_capture/`). No gain, tolerance, speed, or `open_loop_control` change.
Box collision was not disabled. n=3 was not started. Sim is stopped.

## What was recorded

Opt-in `M3_CONTACT_CAPTURE=1`. The driver refuses the certified route unless,
before the first leg: the spawned SDF is the static carry model and contains
the contact sensor, the follow trace is live, pose/info is being recorded, and
`/pickup_box_contact` has a publisher. The world Contact system only publishes
(gz-sim ign-gazebo6 `Contact.cc`); it writes no force. With no sensor it is idle.
The sensor is not in the default SDF.

Saved from this run: `collision_models/robot.urdf` (suction_panel 5 collisions,
plus arm, camera, mid360, adapter), `pickup_box.sdf` (`<static>true</static>`,
`body_collision`, sensor on that collision). set_pose median interval 0.033 s.
Commanded box pose versus the model pose in pose/info: median 5e-8 m, max 0.023 m.
The `_visual` entity sits at the origin and is not the box.

## Two launches entered no motion

`contact_capture01`: semantic prewarm saw no stats in 100 attempts. The
segmenter had logged ready. The pose file from that launch was one snapshot,
because a streaming pose/info subscriber plus a stamp parser that read `sec`
out of `nsec` kept a single sample. `contact_capture02`: same prewarm, until
the ros2 daemon was restarted and attempt 97 passed; the bag-subscription
check then returned 0 while `bag_record.log` shows the recorder was subscribed.
That check ran across the daemon restart, so the stop was not a real
subscription failure. `contact_capture03` passed prewarm on attempt 3,
preflight rc 0, bag subscribed, and is the run below. Driver rc 0.

## Contact versus joint2 (capture03, sim time)

| leg | window s | joint2 max rad | samples > 0.03 | panel collision_4 | container | arm/camera |
|---|---|---|---|---|---|---|
| transit#0 | 7.39 | 0.0004 | 0 | 0 | 0 | 0 |
| transit#1 | 4.81 | 0.0734 | 97 | 1416 | 0 | 0 |
| traverse | 6.29 | 0.0212 | 0 | 0 | 0 | 0 |
| insert | 1.65 | 0.0084 | 0 | 288 | 0 | 0 |
| descend | 1.84 | 0.0181 | 0 | 871 | 0 | 0 |
| return (after release) | 10.62 | 0.0004 | 0 | 0 | 10619 | 0 |

Every under-track sample of transit#1 has a panel contact within 0.05 s
(fraction 1.0). The only panel collision that appears is
`elfin_link6_fixed_joint_lump__suction_panel_collision_4`. Insert and descend
have the same pair while joint2 stays at 0.008 and 0.018 rad. The pair is
therefore present for the error and also present without it.

Arm links, camera, mid360, and the adapter: zero contacts in 59993 messages.
The sensor path is demonstrated by those messages, so this absence is
evidence, not a silent sensor. Container contact is only after release
(follow trace already stopped); the carried box did not meet the container
during transit#1.

Every parsed contact has depth 0 and force 0. A synthetic message with a
non-zero wrench is parsed by the same code, so the live messages did not
carry a non-zero depth or wrench. Pair identity is known; penetration and
force magnitude are not.

## Not claimed

The panel contact is not shown to cause the joint2 error. A contrast that
removes only `suction_panel_collision_4` from the Gazebo model (box collision,
the other four panel collisions, and MoveIt unchanged) would test whether that
pair is necessary. Not run.

## Summary

Original note excerpt; retained as a historical claim, not a new task verdict.

> Opt-in `M3_CONTACT_CAPTURE=1`. The driver refuses the certified route unless,
> before the first leg: the spawned SDF is the static carry model and contains
> the contact sensor, the follow trace is live, pose/info is being recorded, and
> `/pickup_box_contact` has a publisher. The world Contact system only publishes
> (gz-sim ign-gazebo6 `Contact.cc`); it writes no force. With no sensor it is idle.
> The sensor is not in the default SDF.

## Pointers

- `docs/agents/reviews/2026-10-08_1004_st09-static-payload-contact-priority.md`
