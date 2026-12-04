# 2026-10-08 -- Removing suction panel p04 collision drops the joint2 error

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

The approved contrast, not a product fix. Commit `4319441` adds
`ELFIN_GZ_STRIP_PANEL_COLLISION`: it removes one `<collision>` mesh from the
URDF file `ros_gz_sim create` spawns. MoveIt, the frame identity, the visual,
the other four panel collisions, and the box collision stay. Unset, nothing
is removed. Gain, start gate, and wait policy were not changed. n=3 was not
started. Sim is stopped.

`collision_4` is p04. sdformat's URDF reducer names the collisions lumped
onto `elfin_link6` as `suction_panel_collision_<count>`, and this URDF's
order puts p01..p05 at counts 1..5 after link6's own collision. p04 is the
bottom plate on the suction-cup side (`suction_panel_mount.urdf.xacro`).

## Runs

Baseline `contact_capture03` (p04 present). Contrast
`2026-10-08_panel_p04_off01` (p04 collision absent, visual kept; the
pre-motion gate recorded `suction_collisions_left: 4`). Both are the deploy
carry-on rehearsal, driver rc 0, one place succeeded.

Submitted transit#1, the leg that under-tracked:

| | points | duration s | joint2 start | excursion rad | peak speed |
|---|---|---|---|---|---|
| p04 on | 10 | 3.157207 | -1.733622 | -0.258622 | 0.14305 |
| p04 off | 10 | 3.157291 | -1.733622 | -0.258502 | 0.14298 |

## joint2 |reference − actual| max

| leg | p04 on | p04 off | panel contacts on / off |
|---|---|---|---|
| transit#0 | 0.0004 | 0.0004 | 0 / 0 |
| transit#1 | 0.0734 (97 samples > 0.03) | 0.0144 (0 samples > 0.03) | 1416 / 0 |
| traverse | 0.0212 | 0.0212 | 0 / 0 |
| descend | 0.0181 | 0.0046 | 871 / 0 |

With p04 gone, the whole run's 59363 contacts are the box against the
container only. No suction-panel collision, including the other four,
touched the box. Traverse, which never had the p04 contact, is unchanged
at 0.0212 rad.

## What this decides

The joint2 shortfall on this transit is caused by `suction_panel` p04
contacting the static followed box. Removing that one Gazebo collision,
with the trajectory matched to 0.0001 rad, takes the peak from 0.073 rad
to 0.014 rad.

The product still has the collision. joint2 is not fixed. The repair that
follows is a filter or a follow change for this interface pair, not deletion
of the box collision and not a gain change. Not done in this run.

## Summary

Original note excerpt; retained as a historical claim, not a new task verdict.

> Baseline `contact_capture03` (p04 present). Contrast
> `2026-10-08_panel_p04_off01` (p04 collision absent, visual kept; the
> pre-motion gate recorded `suction_collisions_left: 4`). Both are the deploy
> carry-on rehearsal, driver rc 0, one place succeeded.

## Pointers

- `docs/status/evidence/agent_contract_repair/20261117/originals/docs/agents/eng/2026-10-08_1115_p04-collision-contrast.md`
