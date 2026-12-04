# 2026-11-26 -- Capacity snapshot clock and pickup capture

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- base_revision: 2d8f88d4bad0f686c5e1b6f7fb549ba211fa9091

## Summary

User authorizes one Codex as engineering/reviews/test; no external dispatch or independent-review claim. Attachment generation retains coverage1 PASS, original3 1/3 then empty-tool STOPPED with native INVALID_QUERY_TIME. Capacity unstarted. Native clock-before-writer-lock ordering reproduces a real concurrency defect; historical failed query/evidence operands were not logged, so exact live scheduling remains unproven.

## Changed

Sample ROS time after acquiring the O store lock, using that time for verified-region expiry and immutable snapshot selection. Release store lock before lease-directory locking. Fixed-time offline semantics, future-time refusal, stale/epoch/revision/pressure gates stay intact. Typed refusal records exact operands/map identity without new IDL. GetSnapshot and WaitSnapshot use the same boundary. Local clock callback must be nonblocking/non-reentrant; no clock jump callback enters this store.

Separate RGB gap: selected409.926s, nearest retained409.795s, no memory eviction or exact post-freeze callback. Other subscriber's RGB410.850s cannot substitute. Actual native controlled scheduling: default-group blockage retains5/15 published frames; dedicated group15/15 and exact selected context. Driver acquisition now has one ordered callback group per stream, as its existing failure collector does. Keep sensor QoS/depth,8s/256MiB retention and67ms association unchanged. Record full retained RGB timestamps. This removes proven head-of-line blocking; it does not prove historical transport loss cause or guarantee best-effort delivery.

## Verification

- Installed old-core concurrency control03 reproduces INVALID_QUERY_TIME; fresh time passes; truly future query refuses. Prior compile/fixture failures retained.
- Release native CTest14/14 pass, including new concurrent read/try-busy/future/fixed/stale checks and verified-empty expiry at sampled time. First unoptimized build failed instruction-shape hot-path check (0 inline clock sites); long unoptimized freespace test was terminated after8min. Release matches production build mode; no test threshold changed.
- Source capture/driver/audit116 tests pass, including actual ROS driver subscription behavior. First launcher failed collection due auto-loaded launch_testing plugin/fixture path; no tests executed. Corrected launch disables plugin autoload and sets explicit fixture/source paths, preserving failed output.
- Next: installed native server/control, clean build/regression/newfreeze/fresh rehearsal; only then new scored ladder. No old scored retry.

## Pointers

- `docs/status/evidence/capacity_closure/20261125/attachment_generation/failure_review/`
- `docs/agents/eng/2026-11-25_2100_capacity-monitor.md`

## Installed qualification

Clean producta630ee19 build16packages157.75s/no drift. Installed399+198=597 tests exact collected/executed,zero noninstalled modules;302 install checks+explicit worker byteproof. Native safety3/IK1/view1/attachment9/Ostale1/Ofuture1/drivercapture1 and installedcore clock+expiry2 pass;17CLIcontrols. Newfreeze90116c4f binds7490 with plan d85e04c9;freshrehearsal active. Setup mistakes retained in clock_generation/engineering/SETUP_CORRECTIONS.md;no nativecase ran in failed setup. User-authorized same-owner release is not independent certification.
