# CP4 — frame baseline/debt and call-route audit

- Frame baseline (A/frame-baseline): exit0, baseline_pass=true, 50/50 cases, 0 failed, 0 errors.
- Frame migration (A/frame-migration): exit2 — expected debt, migration_ready=false, 27 pending interfaces retained; interface ID set identical to E/frame/audit27.json obligations (F01…F27); no historical receipt refreshed, no obligation removed.
- E/frame/audit27.json read: F27 (exact-acquisition cargo observation → released cargo association and O source provenance) remains "pending adoption" — O replacement unadopted outside the direct-observer O route. Unrelated runtime-adoption debt NOT relabelled pass.
- Call-route audit: scripts/joint_plan/audit_call_routes.py exit0, 333 edges / 360 files; edges + source_hashes byte-identical to E/call_routes.json (revision field differs by design: 7c7a08e9 current vs 48382c6f at freeze). Static inventory only; no runtime inference.
- Three show-args probes: passed in CP1 (exit0, byte-identical logs).
- No selected-path geometry/identity/dependency failure encountered. Global frame migration remains incomplete (27 pending) — historical GEN4 FAIL_INCOMPLETE and GEN5 records unchanged.
CP4 PASS (baseline pass + retained debt).
