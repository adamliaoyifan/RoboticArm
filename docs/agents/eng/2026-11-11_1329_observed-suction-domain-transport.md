# 2026-11-11 -- Observed suction-domain transport prerequisite

- completed_at: n/a
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-1-DOMAIN
- base_revision: d5a47752
- started_at: 2026-11-11T10:50:14+08:00

## Summary

Expose the conservative same-acquisition observed top domain as an opt-in typed
perception output. This is measurement transport, not directed suction quality,
multiview fusion, inferred filling or complete planner adoption.

## Requirement

Retain unknown cells, exact acquisition nanoseconds, observation identity,
measured box geometry and contact-model identity. Never mint an observed outline
from a fitted box or substitute a previous valid frame. Preserve legacy quality
and detection behavior until the separately reviewed adoption boundary.

## Changed

Added bounded SuctionTopDomainV2 message and immutable ROS-free domain with
canonical metadata/support digest. Export copies actual whole-cell support,
plane basis and measured dimensions; rejects unmeasured height, stale generation,
malformed geometry and mismatched frames. Detector publication is disabled by
default and emits an explicit current-frame invalid result when unavailable.
The one-million-cell limit bounds resources; it is not a hole-filling threshold.

## Verification

Isolated generated-message build passed. Focused transport, containment,
evaluator, detector boundary and joint-operation regression: 173 passed,
1 skipped (existing opt-in latency benchmark). Real generated CDR round trip
preserves exact nanoseconds. Synthetic measured depth dropout removes support;
export on/off retains the same legacy quality decisions. No live sensor,
fusion, latency, deployed atlas or physical execution claim.

## Result

Prerequisite committed at `68999eb3`; ST-1-DOMAIN remains claimed/open. Actual directed
footprint quality, pre-grasp view fusion and preparation-service consumption
remain required. User confirmed both sensors on the wrist and pre-grasp views;
no inference-only support rule or numeric filling bounds were approved.

## Pointers

- `docs/agents/discuss/2026-11-11_1049_joint-grasp-top-domain.md`
- `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-1-DOMAIN/transport_02/`
- `src/luggage_msgs/msg/SuctionTopDomainV2.msg`
- `docs/architecture/sensor_data_pipeline.md`
