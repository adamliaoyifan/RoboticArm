# 2026-09-15 -- Site no-GPU verify handoff

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Added live preprocessor profile B (`preprocessor_d555_site.yaml`: humble pair/gate, `use_sim_time` false) and made `hardware_pick.sh` default `semantic_device:=cpu` when `nvidia-smi` fails. Pointed `hardware_pick.launch.py` A/B at the site yaml instead of the replay overlay. Wrote the cell SOP at `docs/status/site_no_gpu_verify.md` for the ThinkPad agent (Phase 0 dump/worktree through sealed pick, no place).

## Pointers

- `docs/status/site_no_gpu_verify.md`
- `src/luggage_perception/config/preprocessor_d555_site.yaml`
- `src/luggage_perception/config/preprocessor_d555_live.yaml`
- `src/luggage_planning/launch/hardware_pick.launch.py`
- `deployment_ws/scripts/hardware_pick.sh`
- `deployment_ws/README.md`
