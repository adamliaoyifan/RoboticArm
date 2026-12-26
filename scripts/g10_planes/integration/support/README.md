# S0 held-box replay

Run on an isolated host with the D2 Release install and a clean checkout. This fixture opens three local planning services. It has no actuator, production plan issuance or shared map publisher. The services use the S20 scene-based URDF and SRDF, the configured static work surfaces and a controlled cuboid with front opening. No pickup messages are required.

The trial uses a 1.2 × 1.2 × 1.58 m empty cuboid at (−1.50, 0, 0.53) m in world coordinates. Its floor is at container Z = 0. All five 20 mm walls are outside the usable cuboid. The fixture approximates the available height in the deployment configuration, rounded down to the 20 mm grid. It does not represent the airport ULD mesh. The wrist starts at (−0.47, 0.42, 1.31) m. The local +Z tool axis points down. Every case uses the same joint vector. The exact known rigid box has centered attachment with zero geometry uncertainty. The recorded mass uses the catalog volume fit. Dynamic load retention is outside this kinematic trial.

```bash
export G7_UNDERLAY="$HOME/ADAM/g7-on-ab-d2"
root=scripts/g10_planes/integration/support
out=$(mktemp -d "$HOME/RoboticArm-master/docs/status/evidence/g7-prescan/S0-XXXXXX")
"$root/run.sh" unit "$out/unit" 183
"$root/run.sh" smoke "$out/smoke" 183
"$root/run.sh" controls "$out/controls" 183
"$root/run.sh" timing "$out/timing" 183
"$root/run.sh" matrix "$out/matrix" 183
```

Choose an unused local ROS domain. Each invocation needs a fresh output path. The optional `HELD_SHARD` value 0, 1 or 2 partitions the matrix by CSV row index modulo 3. All three partitions must be accounted for. Timing uses one warm-up pair and five subsequent pairs of carryon and R08. There is no equivalent held-start D2 time baseline. Record absolute wall and virtual motion durations separately.

Read `native/results.jsonl`, the per-request selection, attempts, path, feedback and observation records, and the service CDR manifest. A path needs three native proofs. The ideal controller reads back joint positions at the requested times. The release feedback pose drives an inelastic level-floor landing and a second independent check of the retreat against that retained body. The controlled camera uses the settled body to generate optical returns. The native observer integrates them and D2 must adopt a fresh top, then reject the original target on the new occupancy. Fresh-top coverage alone cannot establish payload dynamics or real camera visibility. The moment the fixture loses confirmation it stops with the corresponding ownership state.

For an independent geometry survey, source `scripts/g10_planes/f06f/env.sh` and `scripts/g10_planes/r1948_common.bash`, add `$PWD/scripts` to PYTHONPATH, run `build_r1948_restore "$out/restore"`, then `python3 -B -m g10_planes.integration.support.r1948 "$root/CASES.csv" "$out/restore" "$out/survey"`. Restore the original R1948 checkpoint without editing it. This survey never starts motion. It reports eight directions plus the upright automatic query for each size.
