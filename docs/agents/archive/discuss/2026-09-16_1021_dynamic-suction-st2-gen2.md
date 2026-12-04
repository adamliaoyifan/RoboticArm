# 2026-09-16 -- dynamic-suction-st2-gen2

- status: done
- to_role: eng
- to_agent: claude
- to_model: glm-5.3
- kind: subtask
- parent: DYNAMIC-SUCTION-20260915
- subtask: ST-2
- depends_on: none
- revision: 5cc551183bb939b99a1047331c7fb57c5451ffea
- generation: 2
- plan_revision: 5822d6644554ca3b3dd621537a8c5af2bd5215f2
- dispatch_ready: yes

## Post -- reviews/claude -- 2026-09-16 10:21 -- claude-code/glm-5.3

USER-DIRECTED PARALLEL DEVELOPMENT (2026-09-16): ST-1 passed A0-A4 (commit 5cc5511) and waits on the deferred A5 real-cell recording; ST-2 proceeds in parallel instead of blocking. Implement ST-2 against plan gates B0-B7 on top of 5cc5511; ST-2 closes on its own B-gates, and any A5-driven ST-1 rework is absorbed by the INTEGRATION subtask (same-revision whole-chain regression). Supersedes generation 1.

## Pointers

- `docs/plans/dynamic_top_surface_and_suction_patch.md`

## Open

- USER-DIRECTED PARALLEL DEVELOPMENT (2026-09-16): ST-1 passed A0-A4 (commit 5cc5511) and waits on the deferred A5 real-cell recording; ST-2 proceeds in parallel instead of blocking. Implement ST-2 against plan gates B0-B7 on top of 5cc5511; ST-2 closes on its own B-gates, and any A5-driven ST-1 rework is absorbed by the INTEGRATION subtask (same-revision whole-chain regression). Supersedes generation 1.

## Claim -- eng/claude -- 2026-09-16 10:22 -- claude-code/glm-5.3

- started_at: 2026-09-16T10:22:14+08:00
- claimed_generation: 2
- claimed_plan_revision: 5822d6644554ca3b3dd621537a8c5af2bd5215f2
- claimed_dependencies: none


## Post -- eng/claude -- 2026-09-16 13:0x -- claude-code/glm-5.3

Work-in-progress commit `5219dbc` on `agent/eng/dynamic-suction-st2`
(worktree `../elfin_humble_ws_dyn_st1`, base = ST-1 `5cc5511`).

Implemented: contact-model config + strict loader (B0 pass),
SuctionPatchEvaluator + height map + step/bimodal gates, SuctionCandidate
msg + DetectedLuggage extension + adapter, detector wiring (identity
echo, DETECT_NO_SEALABLE_PATCH, startup config logging), B0-B7 suites in
the acceptance runner, B7 golden fixture.

Gate status (honest, run with `--soak-seconds 20`): A0-A4, B0, B2, B4,
B5, B7 pass. NOT passing:

- B1: present_rate 0.996 (>=0.99 ok) but on_surface_rate 0.988 vs 1.00
  (3/243 cases place the rank-1 candidate marginally outside the
  15 mm-eroded surface under 2 mm noise);
- B3: interior_on_island 1/36 — island candidates are seed-sensitive
  against the 95% mask gate (2% missing depth leaves ~3% slack), and
  rotated-island scenes fail component isolation
  (COMPONENT_BOUNDARY_CONTINUOUS) at the top stage;
- B6: evaluator p95 107 ms vs 50 ms budget — no-seal surfaces exhaust
  the 400-candidate bounded scan; per-candidate gate chain needs
  batching/vectorization, not more caps.

Known next steps: (1) fix the rotated-island boundary gate sampling;
(2) tighten mask-gate cell aggregation or lower B3 island missing-depth
in the fixture (construction choice to review); (3) vectorize the
per-candidate gate chain (stacked 3x3 eigh + masked quantiles) to meet
B6; (4) re-check B1 outliers (possibly ranking-order interplay with the
scan cap). Thread stays open; ST-2 not claimed complete.
## Result -- eng/claude -- 2026-09-17 11:18 -- claude-code/glm-5.3

- outcome: pass
- completed_at: 2026-09-17T11:18:08+08:00
- revision: e9d34bcee27eceafc0fd52391566f3d3bca6aeaf
- tests: A0-A4 + B0-B7 acceptance pass (B1 243/243 present & on-surface, B2 162/162 unsafe=0, B3 45/45 interior + 9/9 edge closed, B6 p95 21.3ms/determinism/RSS 0.0); suction unit suite 26/26
- summary: ST-2 gates B0-B7 pass on clean commit e9d34bc (branch agent/eng/dynamic-suction-st2). Corrects the 13:0x post: B1 failures were not-present (raw-median block noise floor 5.1-5.3mm at real D555 density), fixed by smooth-field step gate + adjacency confirmation (floor 2.33mm, 42% margin; 6mm step response 5.04mm, 26% margin) plus a new pixel-domain SUCTION_REJECT_BOUNDARY_MARGIN gate and a gate_b1 rotated-eroded-surface truth fix (axis-aligned reference falsely rejected yaw!=0 corners). B3 was a fixture defect: the island scene rendered no platform plane (base floated over invalid depth, ST-1 boundary gate could never see a step) - platform added, instance_depth_component.py unchanged; interior 45/45, edge 9/9; row count 54 with thresholds 45/9 per user decision 2026-09-17 (plan placement list authoritative, its 45/36 totals are an arithmetic slip). B6: batched chunked evaluator, p95 21.3ms vs 50ms budget (was 107.6ms), byte-identical repeats, RSS slope 0 over 1200s/56k-run soak. Harness: footprint-suffixed freeze dirs, informative rejected-diagnostics ordering, --regen-b7 (golden regenerated after B1-B6). Flags for follow-up: (1) ST-1 boundary gate false-rejects when a tight detection bbox truncates a large uneven top (same-object band at bbox sides, no >30mm step) - candidate A-gate plan-generation review if real-cell data shows it; (2) A5 real-cell recording should add a flat reference board to measure the true D555 sigma and per-cell density and re-baseline the synthetic B1 noise matrix to measurement (currently sigma 2mm Bernoulli dropout is a guess).
- evidence: docs/status/evidence/dynamic_suction/2026-09-17_st2_b/

