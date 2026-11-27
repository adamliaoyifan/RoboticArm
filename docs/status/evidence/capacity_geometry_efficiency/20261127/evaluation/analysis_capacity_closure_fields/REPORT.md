# Capacity closure fields and closest-document supplement

Static review of the frozen `6ca6abfb7f59bf5ce2736a12f3e8851d3dbc7ddd` campaign contract and reporter, plus already closed seed1. This does not evaluate the campaign outcome. No other case runtime input or future box sequence was read; no ROS/native/sim was invoked and no frozen product file was modified. The existing `analysis_seed1_terminal` package and its manifest remain unchanged. Source identities and selected raw fields are in `review.json`; `review.py --check` reproduces this bounded capture from the named sources.

## Corrected terminal-field finding

The original closed seed1 `driver/manifest.json` **does have** root `reason="RuntimeError:PREPARE:SEARCH_INCOMPLETE"` and `stop_classification="search_incomplete"`. Its SHA-256 is `63ce6ae09c169d7752b51fdf753cd127830b0875fa8c1e4bff4aae9f79e20115`. These agree with cycle index 2 and `box2_prepare.reason`. The previous informal suggestion that the original lacked these fields came from inspecting the selective `analysis_seed1_terminal/driver_manifest.json` projection, which omits them. That inference was incorrect and is superseded here. The projection remains a valid bounded input for its original terminal analysis.

The static reporter boundary is narrower: `engineering/campaign_report.py:291–292` uses `.get()` for these two root fields and does not reject missing/null values. Thus null fields are possible for another input schema, but **are not an observed seed1 defect**. Preserve and report the actual root values; use cycle/stage/response/trace corroboration when explaining their cause.

| Closure field | Authoritative source and consistency check |
|---|---|
| Case finished / runner outcome | Case `manifest.json.finished_monotonic_ns` / `outcome`; missing finish means running, not a terminal product result. |
| Raw terminal reason / category | Driver root `reason` / `stop_classification`; match last failed `cycles[]` row and the corresponding `stages[]` row. Keep wrapper error and category distinct. |
| Product endpoint result | The matching Prepare response `success` / `reason`; seed1 box2 is `false` / `SEARCH_INCOMPLETE`. |
| Search stop mechanism | The same response trace `search_completion.terminal_reason`, `phase`, `limits`, `consumed`, `remaining`; seed1 is `SEARCH_DEADLINE`, upper phase, consumed slot/native/branch 7/13/25. Do not infer mechanism from the common wrapper name alone. |
| Completed count and target | Driver contiguous `completed_boxes` indices and unique digests, joined to exact Prepare and executed owner-check targets by `bind_completed` (`campaign_report.py:74–99`). Admission candidates do not count as execution. |
| Incomplete attempted box | Driver `cycles[]` index/status/placed and corresponding stage/endpoint. Seed1 cycle 2 `placed=null` is unconfirmed metadata; no box2 Execute goal was found in the bound terminal audit. |
| Capture and teardown | Case manifest `capture_complete`, `missing`, `residuals_after`; driver `replay_possible` and required window/collector receipts must also be checked. Seed1 reports true / [] / [] and replay possible true. |
| Timing identity / coverage | Official timing identity binds case/driver/report/judge SHA, run path and exact completed `(index,digest)` set (`campaign_report.py:311–331`). Verify coverage separately; host and ROS/sim intervals stay separate and nested durations use unions. |

Seed1 has one completed box and meets its **count threshold**. Its next box terminates with bounded search incomplete. Neither fact means all 64 boxes completed, geometric capacity was exhausted, or population reliability was established. The 1263.965 s outer prepare stage and 1200 s request budget have different owners; the terminal audit separately retains the approximately 0.543 s request-boundary excess and recovery allowance.

## Minimal campaign closing checks

Frozen per-case thresholds are coverage1 ≥ 1, original3 ≥ 3, seed0 ≥ 4, seed1 ≥ 1, seed2 ≥ 4. Apply them separately with AND, not by total/mean or stitched prefixes. Seeds continue to a justified stop or their 64-box cap. A justified bounded stop can coexist with a met count threshold and must still be classified honestly.

1. All five case rows have a closed artifact and a classified termination, or are explicitly `not_evaluated`/invalid with closure withheld. Preserve raw product outcomes and resource/observation/execution/count/time/search/cap causes separately.
2. Match frozen product, installed artifacts, argv/config/assets/collector identities and protected hashes. Use zero scored retries; preserve all attempts and startup failures. Maximum scored units are 196; each seed wall allowance is 43,200 s. Resource stops retain their own evidence and do not become geometry exhaustion.
3. Reconcile contiguous completed indices and digest-bound Prepare/Execute targets, attempted/incomplete cycle, then apply the five count thresholds. `target_met` at reporter line 361 is only this count comparison. The reporter's exit 0 excludes its `evidence_invalid` rows; it does not prove all rows finished, all counts passed, or all required capture/timing checks passed.
4. Require all plan-mandated capture artifacts and stage/clock/identity coverage, explain absent samples as `not_evaluated`, preserve failed-case replay dependencies, and verify zero residual processes. `capture_complete=true` alone does not replace the specific collector and timing identity checks.
5. Bind engineering evidence independently: O2 controls retain 107 release-overlap negatives and zero qualified-positive false rejections; O3 requires complete certified score/selection replay; O4 requires five alternating pairs of the same 14,459 requests, median scene-preparation reduction ≥ 20%, per-request P95 no regression and collision parity 100%. Do not substitute the finite capacity count for these gates or descriptive compactness for capacity improvement.
6. State unresolved scope: the frozen bundle declares spatial geometry update `not_evaluated; temporal evidence only; retained bound unchanged`. No absent stacking sample, spatial qualification, hardware/population reliability or physical maximum is promoted to pass. O6 closes only with the qualified-entry retention/deletion ledger, retained hashes/replay links and actual allocated-byte accounting; no arbitrary freed-GiB threshold is introduced.

These are closing checks for the parent report, not new acceptance thresholds. This review has not run them against any active case or produced an overall verdict.

## Placement document consistency

At review time `docs/architecture/placement.md:131–132` still said production continues at most one regional sweep. `search_schedule.py:109–119` sets the improvement deadline once to first-certification time plus half the remaining planning time; its completion check has no regional-turn ceiling. Existing phase deadlines, request/placement/native/branch caps, cancellation and stream exhaustion still apply. `planner.py:255–277` starts that window after certification, retains an incumbent across unsuccessful improvement, and rejects cancellation. Existing `test_compact_layout.py:62–73` explicitly sets `region_count=3`, `turn=30`, observes unfinished improvement, exhausts the native credit cap and reaches completion at time 55. This is source review of existing coverage; no test was executed here.

The package README at line 169 already permits more than one regional round. The reviewed architecture, schedule, planner, test and package README were identical in the primary workspace, frozen worktree and frozen Git revision. The architecture file SHA was `b23da8449e7a33146d6c65be93d7b7124af48dc2b82d992d7ab0c9cb1fed2b75`. Neither workspace's architecture path is directly listed among the bundle's 7,611 `protected_files`; the other four files' frozen paths are listed. This describes the direct file registry, not a blanket permission to change campaign inputs. The source comparison and proposed wording are recorded in `placement_doc_review.json`.

Replace architecture lines 129–133 with:

> Region-turn diagnostics count admitted opportunities, not producer ticks.
> An optional certified incumbent retains its own candidate and exact scene identity.
> After first certification, production may continue beyond one regional round,
> bounded by half the search time remaining at that first certification, existing
> phase deadlines and request/placement/native/branch caps, and stream exhaustion.
> A failed improvement cannot erase the incumbent. Cancellation or latest-map/observation refusal still forbids issuance.

Lines 134–136 also give an old abbreviated ranking that places depth ahead of all spatial preferences. The same document's current lines 713–733 specify the fixed certified depth window, hull-boundary preference, rectangle/connected-area bands and subsequent tie order. Avoid two differing summaries by replacing the old ranking sentences with:

> Certified solutions follow the fixed depth-window and geometry preference order in “Compact placement proposals and selection” below. These are soft geometry preferences, never reachability or future-capacity certificates.

Retain the following atlas-missing/zero-seed sentence. The parent owns any document edit; this supplement changes no architecture or product source.

After this source review, the parent reported applying equivalent wording in commit `c1991127`. The SHA and line ranges above deliberately remain the reviewed pre-change state; this supplement does not mix in the newer bytes or independently certify that commit.

## Verification and limitations

Two recorded computational attempts passed: initial capture and byte-identical read-only recapture. There were no failed script attempts. The mistaken inference about omitted projection fields is explicitly corrected above; it is not hidden as a failed computation. The separate placement review is a source audit, not a behavioral rerun. This small supplement uses existing archived source objects with SHA bindings and selected raw field projections instead of duplicating the frozen source tree.
