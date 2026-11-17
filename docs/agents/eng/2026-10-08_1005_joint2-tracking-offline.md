# 2026-10-08 -- Joint2 residual tracking error (offline, no new sim)

- role: eng
- agent: cursor
- model: claude-sonnet-5.5
- cli: cursor
- status: done

Decision: `docs/agents/reviews/2026-10-08_0940_st09-joint2-tracking-priority.md`.
Input: `capture02` (`docs/status/evidence/two_box_confirm/2026-10-08_reference_capture02/`).
Outputs there under `joint2_tracking/`: `joint2_tracking.json`,
`joint2_tracking_phase_table.md`, `joint2_tracking.png`. Tooling commit
`29078e5` (`scripts/st09_i/joint2_tracking_analysis.py`, `..._figure.py`, 4
synthetic tests). No sim was started; no gain, tolerance, speed or
`open_loop_control` change.

## Corrections adopted

- The leg analysed is the **second `transit` leg of capture02 (3.16 s)**. Run08's
  ~26 s transit-2 is a different trajectory and is not in this run; no
  comparison is made. My earlier note called the 26 s leg "traverse"; wrong.
- "Fitted delay ~0.1 s" is a fit parameter, not a transport latency (see 2).

## Findings (direct measurement unless marked)

1. **Submitted trajectory -> reference is lossless.** Reference = cubic Hermite
   of the submitted q and v (max deviation 0.0004 rad; linear would deviate
   0.004). Reference starts 0.008 s after the controller accept; accept is
   0.065 s after submit. Receive-minus-stamp latency of both streams: median
   0.3 ms, max 2.6 ms; `feedback` equals `/joint_states` at the same stamp
   (6864 of 6870 stamps, max delta 0.0). So stage 1 and the stream alignment
   explain none of the joint2 error; everything is reference -> actual.
2. **The "0.1 s" is a first-order servo lag, not a delay.** Joints 1,4,6 follow
   speed = K * (reference - position) with K = 9.9/s (1/K = 0.101 s) at 0.0002-
   0.0013 rad rms; this fits better than a pure delay on all six joints
   (joint1 0.0002 vs 0.0010 rad). K is a fitted description. The plugin log
   says `position_proportional_gain has been set to: 0.1` although the sim YAML
   says 0.8 under both `gz_ros2_control:` and `controller_manager:`; 0.1 x the
   100 Hz update rate = 10/s matches the fit (that product is my inference
   from the data, not read from source). Why the YAML 0.8 does not reach the
   plugin was not investigated.
3. **Joint2 does not follow that law in this leg.** Delay-compensated residual
   (common tau 0.105 s from joints 1,4,6), rad:

| phase | sim s | joint2 rms / max | joints 1,4,6 rms / max (worst) | joint2 own-tau (0.6 s) rms / max / trend rad/s |
|---|---|---|---|---|
| accel | 66.23-67.45 | 0.0031 / 0.0122 | 0.0015 / 0.0021 | 0.020 / 0.036 / -0.035 |
| cruise | 67.45-68.16 | 0.0311 / 0.0532 | 0.0027 / 0.0051 | 0.033 / 0.039 / +0.023 |
| decel | 68.16-69.39 | 0.0735 / 0.0820 | 0.0021 / 0.0045 | 0.032 / 0.052 / +0.060 |
| hold | 69.39-70.68 | 0.0405 / 0.0686 | 0.0005 / 0.0016 | 0.036 / 0.053 / -0.043 |

   Joints 3 and 5 move < 0.01 rad in this leg (low signal, excluded). Joint2's
   own best delay (0.6 s) leaves 0.02-0.04 rad rms with a trend that changes
   sign per phase, so no stable delay or offset describes it. Best first-order
   gain for joint2 is 1.2/s versus 9.9/s, and still 0.017 rad rms.
4. **Delivered speed plateaus.** Joint2 delivered speed stays 0.05-0.09 rad/s in
   every phase (medians 0.054, 0.083, 0.063, 0.054) while the model demand
   K*|e| rises to 0.88 rad/s; correlation of delivered speed with demand
   -0.04. In accel, demand is below ~0.09 and joint2 tracks (resid 0.003);
   it departs once demand exceeds that.
5. **End hold is constant-rate, not exponential.** Error falls linearly at
   0.053 rad/s (rms 0.0010 rad) from 0.069 to 0.005 rad over 1.2 s;
   exponential fit rms 0.0095, and K alone would decay in ~0.1 s.
6. **Dependence across the ten legs** (delivered/demand, median, joint2):
   transit leg1 0.11 (payload, -0.26 rad), descend leg4 0.07 (payload,
   -0.03 rad); traverse leg2 1.01 (payload, -0.67 rad, 0.215 rad/s, q2 -2.02 to
   -2.62), retreat leg7 1.01, return leg8 1.01 (no payload, +0.26 rad: the same
   path as leg1 reversed, same peak speed 0.145 rad/s). So joint2 can follow at
   0.2 rad/s with the same servo law; the shortfall appears only in two
   payload-carrying legs. Payload state is from the driver log (`vac=1` through
   descend, released afterwards).
7. **Success vs reference.** Success came 0.011-0.017 s after the reference end
   on every analysed leg; actual error at success never exceeded 0.069 rad
   against a 0.30 goal tolerance, so the tolerance never bound and this data
   cannot show whether it participates. The installed controller is
   `joint_trajectory_controller` 2.53.3 (humble); I did not read its success
   code, and the timing observation does not prove success looks only at the
   reference.

## Configuration facts (frozen files)

JTC loaded from the sim YAML (log: `splines` interpolation, command interface
position, state interfaces position+velocity, 50 Hz state, 20 Hz action monitor,
`allow_nonzero_velocity_at_trajectory_end` warning confirms the YAML section).
`open_loop_control: true`, goal tolerance 0.30 (joint2), `goal_time` 5.0.
URDF: joint2 effort 200, velocity 1.57, damping 40, friction 40 (others 10 or
25/15); links 1-6 have gravity disabled in the sim URDF. Repo comment says the
plugin writes `JointVelocityCmd` for position commands. No effort/force data
exists in the run, so **no load-saturation inference is made**; the payload's
mass and any contact are not in this data either.

## What is not distinguished

Direction (negative), payload and pose co-vary in the two failing legs: the
only positive-direction leg on the same path had no payload. This data cannot
separate payload, direction, pose-dependent friction or contact. Run08's
26 s trajectory remains unverified.

## Proposed controlled experiment (not run; needs a decision)

One non-scored sim, no tolerance/gain change, with joint force capture from the
simulator if obtainable (otherwise state it is absent): replay the identical
leg1 trajectory (a) with the payload attached, (b) with the vacuum released and
no payload, (c) reversed with the payload attached; compare delivered/demand
for joint2. (a) vs (b) isolates payload; (a) vs (c) isolates direction.
Not three boxes.

## Summary

Original note excerpt; retained as a historical claim, not a new task verdict.

> - The leg analysed is the **second `transit` leg of capture02 (3.16 s)**. Run08's
>   ~26 s transit-2 is a different trajectory and is not in this run; no
>   comparison is made. My earlier note called the 26 s leg "traverse"; wrong.
> - "Fitted delay ~0.1 s" is a fit parameter, not a transport latency (see 2).

## Pointers

- `docs/agents/reviews/2026-10-08_0940_st09-joint2-tracking-priority.md`
- `scripts/st09_i/joint2_tracking_analysis.py`
