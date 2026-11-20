# G5 startup observation and capture repair

Product behavior: dff6e5cc. Final tested tree/build receipt: 3bade5782bb9ce23810c76d72afd1a4e074de785 plus the preserved unrelated dirty baseline. Engineering performed zero live simulations. Previous g4/g5 results and original3 not_evaluated remain unchanged.

## Findings and changes

Archived g5 had integration receipts but zero free/hit updates: its only startup view observed pickup. Independent offline FK using the archived exact model showed that the legacy portal pose also points down; selecting a pose by name would repeat the mistake. Generation 1 was superseded before acceptance. check_site_views.py/site_views.json preserve this central-ray counterexample; it is not a whole-FOV, occlusion or collision proof.

Observed-only now proposes one uld_aperture_aim camera pose from the active scene aperture and current CameraInfo. The optical axis points through the aperture centroid; outside standoff fits its corners to the measured image. Actual CameraInfo and IK request/response are retained. Collision-aware MoveIt IK produces joint intent, then the existing MoveGroup route executes only with its full-arm collision validation and a request-local box enclosing the entire undeclared ULD volume. The guard uses container-absolute bounds transformed into world; its dimensions use interior height, never absolute ceiling. It does not change owner data, physical hull, margins or capacity geometry. Explicit views remain bounded to three; declared-empty default is retained. Valid observation and complete Prepare remain separate requirements; this proposal is not yet live-qualified.

The runner now requires actual recorded prehistory before dispatching a started product driver: all five required topics span ten simulation seconds, max gap one second, within 90 wall seconds shared with existing startup readiness. A single recorder snapshot is checked through its SQLite bytes. Terminal capture waits for five simulated seconds of all required topic arrivals inside the existing failure_hold_s wall cap. Missing/paused/reset clock or topic shortages remain incomplete and preserve the original product reason. The final bag audit remains authoritative. This intentionally adds diagnostic startup time; no cycle-speed improvement is claimed.

The official reference auditor now recognizes qualified observation/initialization refusals as pre-execution stops, with independent no-execute stage/goal/journal and empty-completion proof. Zero completions alone never waives contact evidence. All pose, raw identity, cadence and recorder obligations remain. historical_reference_audit.json re-audits g5 into a NEW file and remains INCOMPLETE: missing map capture and last_contacts raw identity prevent the exception. Old verdicts were not rewritten.

## Verification

- Final installed matrix: 212 passed, zero failed/errors/skips (installed_tests02.log), installed driver and installed helper imports, external pytest plugins disabled.
- Production build02: 15 packages, exit 0, 10.380 seconds, changed_inputs empty. The earlier build01 is retained; build02 freezes the added invalid-intrinsics/incomplete-IK controls.
- Install02: 285/285 checks, including explicit new-module parity/import checks.
- Behavioral controls cover view selection, asymmetric opening projection, transformed unknown guard, actual driver IK-to-guarded-MoveGroup forwarding, failed/malformed IK, invalid intrinsics, recovered versus terminal failures, slow/paused/reset clocks, missing topics, actual SQLite prehistory, and official reference/window CLI healthy/negative cases.
- Supplemental observation transport suite: tests05.log has 218 pass / 1 skip; the optional archived full-model transport fixture lacked its explicit OBSERVATION_RETURN_REPLAY_ROOT. It is outside the final 212-case matrix and is not claimed evaluated.
- Initial test01/test02 failures are preserved: fixture missing site inputs, float-exact dimension assertion, and a synthetic simulated-time cadence at the exact gap threshold. Corrected fixtures retain strict consumer thresholds. The first portal-based green suite was not accepted as proof of a useful view; the FK counterexample drove generation 2.
- 1706 control artifacts are preserved in installed_controls.tar.gz; controls_identity.json records each regular file SHA. Archive contents were verified before removing the duplicate expanded copy. No live actuator was driven by these controls.

## Identity and replay

commands.json contains exact verification, rehearsal, serial campaign and timing argv. evaluator_contract.json describes coverage1 then original3 with a strict completed-box gate. freeze/identity.json and protected.sha256 bind 7463 production/runner/dependency/profile/build files. Freeze checking passed; docs-only later commits do not re-identify product bytes. The dirty-state archive records existing other-agent changes; only the height-consumer table row was staged in AGENTS.md.

To reconstruct source, use the SHA-bound prior source archive, current source_delta.tar.gz and runner_sources.tar.gz recorded in freeze/source_archive.json; verify against the current identity. The prior 722 MiB model archive is referenced without duplicating unchanged model weights. Current selected source hashes are independently recorded by build02. Do not substitute HEAD alone for the tested dirty tree.

## Remaining limits

Actual aperture-target IK, guarded full route, in-domain ray updates, usable preparation corridor and full cycle are not_evaluated live. Additional scan actions, empirical tolerances, a declared-free fallback, structural CAD assumptions and hull shrink are not introduced. Deployment-authoritative structural geometry remains unresolved independently. New finite functional witnesses cannot establish reliability, density or physical capacity gains.
