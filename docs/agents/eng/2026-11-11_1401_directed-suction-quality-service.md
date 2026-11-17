# 2026-11-11 -- Directed observed suction-quality service

- completed_at: n/a
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-1-DOMAIN
- base_revision: f63baa53
- started_at: 2026-11-11T10:50:14+08:00

## Summary

Task-directed contact-quality queries now reuse existing surface gates over the
actual projected physical footprint, with exact requested UV and a fitted
contact height/normal. An independent read-only typed service is wired into the
opt-in perception output. This does not complete the root operation provider,
pre-grasp view fusion, preparation callback or execution adoption.

## Requirement

Preserve complete observed support plus existing margin, physical-model identity,
actual effective quality thresholds and acquisition identity. Do not rotate an
accepted legacy point and reuse its score. Missing support, stale bindings,
nonconvergence or deadline must not create a contact permission. No inference
or reconstruction policy is authorized by this implementation.

## Changed

- Shared surface kernel supports exact polygon masks and subcell UV. Residual,
  normal, step, bimodality and coverage thresholds remain the effective model's
  values. The legacy scan follows its existing path unchanged.
- Immutable context atomically binds observed output, height-map samples and
  policy. Contact pose fitting must stabilize the sampled cell mask; final
  margin-inclusive full support is checked again. Effective policy and sample
  hashes accompany the query/pose/quality evidence digest.
- EvaluateDirectedSuctionV2 has bounded eight-query batches and at most eight
  refinements (compute bounds, not geometric filling thresholds). Identity-
  mismatched or expired batches return no contacts. All-negative coherent
  batches succeed as evaluations; per-contact flags determine quality admission.
- Detector provides the service only with its opt-in observed-domain output.
  Publication pins the matching context; invalid current input clears it.
  In-flight requests retain their immutable snapshot. Context-copy timing is
  observable; no legacy or deployment profile was enabled by this change.
- Empty-subset percentile handling now returns undefined values for the existing
  sample-count rejection rather than indexing beyond the normal array.

## Verification

Generated-message build passed. Final eight-suite regression: 158 passed,
1 skipped (existing optional latency benchmark). Includes actual depth-to-top
factory binding, exact subcell contacts, directed angles, rotated non-square
quality regions and AABB-exclusion, missing cells, stale geometry/policy,
immutable samples, deadline discard and bounded nonconvergence. Real ROS
transport has positive and unavailable-context requests/responses captured as
CDR; both nodes/executor/context terminate and no external process is launched.
No deployment success-rate, real-time, physical seal or whole-operation claim.

First failed run preserves an empty-normal percentile IndexError, fixed without
threshold relaxation. Second failure was an incorrect positive test expectation:
the first legacy-ranked contact genuinely overhangs after rotation. Reproduced
unchanged with raw depth/labels/support/quality boundary capture, retained as a
negative, and separately verified a fully supported interior positive.

## Result

Directed-quality prerequisite committed at `9784cb50`; ST-1-DOMAIN stays claimed/open until
required provider/consumer and reconstruction-boundary review are complete.
Next integration: planning client pins the service evidence, composes the same
measured box-from-contact transform for pick/place and builds OperationCandidate
from legal slots/current snapshots. Root preparation callback and real execution
barriers still require verification. Old atlas remains unqualified; shared
scene-cleanup dirty state has not been frozen for resampling.

## Pointers

- `docs/agents/discuss/2026-11-11_1049_joint-grasp-top-domain.md`
- `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-1-DOMAIN/directed_service_01/`
- `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-1-DOMAIN/directed_quality_01/`
- `docs/status/evidence/moveit_atlas_joint_plan/g1/ST-1-DOMAIN/directed_quality_02_factory_repro/`
- `src/luggage_msgs/srv/EvaluateDirectedSuctionV2.srv`
- `docs/architecture/sensor_data_pipeline.md`
