# 2026-10-19 -- Research RL framework and reward source audit

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Source audit of research HEAD `a5b4daf3985f40aa983cb2e6790e0bc4461267dc`.
Existing dirty documentation and replay script preserved. No training or
simulation was run; findings below are static control-flow observations.

Upstream training entry trains GOPT if no checkpoint, then STEP selection.
GOPT uses MaskedPPOPolicy; STEP uses MaskedMOPPOPolicy, Transformer features,
masked categorical actions, vector critic, custom vendored Tianshou and
Gymnasium environments. Selection actions are item-face choices, placement
actions are EMS indices. Selection scalarizes rewards and critic values
before computing scalar GAE; its critic uses a vector one-step TD MSE.
This corrects earlier shorthand describing vector GAE followed by weighting.

Default selection successful-step reward vector is
`[(V_box/V_bin)/0.125, -time_p/7]`, scalarized by episode preference w.
Face costs are top=0, side=2, front=1, back=3 plus a random surface cost
in {0,2,4}. On placement failure the episode ends and both reward components
become `10*current_volume_ratio`, independently of time preference. With
gamma=1, normalized w and ordinary successful steps followed by failure,
scalar return is `(8*w_space+10)*final_utilization - w_time*sum(time_p)/7`.
Thus even pure-time preference still rewards utilization at termination.

Additional findings:

- Shared default reward_type is step-wise. GOPT placement_env returns zero
  on both success and failure in this mode; make_envs passes the shared
  setting unchanged. Its terminal-named mode instead rewards each successful
  placement by box volume fraction, not merely at termination.
- Selection terminal mode computes terminal utilization minus cavity/volume
  plus 0.005 per packed box, but does not initialize rew_vec before inserting
  it into info. It is not a safe drop-in alternative; empty-volume division
  also needs handling. Neither issue was executed/reproduced in this audit.
- Config has one worker, batch_size=128, num_steps=6, gamma=1,
  lambda=0.97, clip=0.3, Adam lr=3e-6, entropy=0.001, value=0.5.
  Batch size 128 must not be described as 128 parallel environments.
- Top-K trainer is CVAE reconstruction, with default smoke loss
  MSE+0.01 KL+0.1 mask BCE+0.01 smoothness. It has no RL reward.
  Existing progress/audit records describe EMS-only reuse and teacher replay;
  they do not establish a running STEP policy for Elfin.
- No height-roughness, access-loss, robot/J6, or motion-collision reward is
  present in the inspected default selection reward path. Proposed discussion
  rewards have not been implemented there.

## Pointers

- `research/step-bpp-topk/scripts/train.py`
- `research/step-bpp-topk/scripts/gopt_placement.py`
- `research/step-bpp-topk/scripts/transformer_selection.py`
- `research/step-bpp-topk/policy/masked_moppo.py`
- `research/step-bpp-topk/envs/Packing/selection_env.py`
- `research/step-bpp-topk/envs/Packing/placement_env.py`
- `research/step-bpp-topk/cfg/config.yaml`
- `research/step-bpp-topk/cfg/topk/smoke_train.yaml`
- `research/step-bpp-topk/topk/model/cvae.py`
- `research/step-bpp-topk/PROGRESS.md`
