# 2026-09-15 -- Site no-GPU verification review

- role: reviews
- agent: codex-reviews-main
- model: gpt-5
- cli: codex
- status: done

## Summary

Accepted the no-GPU Jazzy site-verification SOP for all steps through sealed pick and `--release`, explicitly excluding `place`, packing, and HB reruns. Confirmed live A/B profile selection and the Phase 0 requirement to wait for a published workstation snapshot branch or bundle before the ThinkPad starts from the master lineage.

## Acceptance

- Phase 0 preserves the dirty site `ros2_humble` tree, then uses a second worktree from a published snapshot or bundle.
- Live profile A is `src/luggage_perception/config/preprocessor_d555_live.yaml`.
- Live profile B is `src/luggage_perception/config/preprocessor_d555_site.yaml`.
- `preprocessor_d555_replay.yaml` is not used in a live pick graph because it is replay-only with `use_sim_time: true`.
- The field run stops at sealed pick plus `--release`; no `place` task is dispatched.

## Risks

- `origin/master` is absent, so any site run before publishing `site/no-gpu-verify` or equivalent bundle would not be reproducible from the workstation master lineage.
- The sealed `hardware_pick_driver.py` cycle and stricter live preprocessor A remain unverified on the no-GPU cell until the field run executes.

## Pointers

- `docs/agents/discuss/2026-09-15_1123_site-no-gpu-verify-docs.md`
- `docs/status/site_no_gpu_verify.md`
- `deployment_ws/scripts/hardware_pick.sh`
- `src/luggage_perception/config/preprocessor_d555_live.yaml`
- `src/luggage_perception/config/preprocessor_d555_site.yaml`
