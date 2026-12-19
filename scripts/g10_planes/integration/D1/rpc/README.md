# Compare directed study requests on the isolated F06F fixture

Build T and D1 in separate trees. Use T at `5e41c63f` for the F06F and v3
sensor fixtures. Set `T`, `D1`, and `OUT` to absolute paths. Use a fresh
evidence directory for `OUT`. Run the two commands in order on an idle domain.

```bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=169 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
probe="$D1/scripts/g10_planes/integration/D1/rpc/run.sh"
(cd "$T" && bash "$probe" "$OUT/reference" "$T")
(cd "$D1" && bash "$probe" "$OUT/candidate" "$T" "$OUT/reference/native/preparation/cases.jsonl")
```

Check `tests.xml` for one passing test per run. Inspect `native/preparation` in
each output directory.

- Read `cases.jsonl` for both automatic studies, four directed requests, and
  ten refusal controls. The first manual request must verify the automatic
  winner. The other three cover the remaining footprints. Compare each
  direction and diagnostic with T. The probe does this with the third argument.
- Open `plus-1` and `plus-2` for sensor records and request and response CDR.
  Follow the summary paths from `study` to the matching attempt and target.
  Read the selected quaternion in `target.json`. T checks the settled pose
  during revalidation. Its summary omits the final world quaternion.
- Use `lookup_ns` for a separate hot lookup on the pinned catalog.
  `rpc_ns` includes transport and response polling. The server reports
  `solver_ns`, `catalog_ns`, and `recheck_ns`. These intervals overlap.
- Check `calls.csv` and `side_effects.csv` for the F06F study listener and
  registry results. Each forbidden effect must have zero calls and one
  offline classification sentinel.

Keep the synthetic results separate from R1948 qualification. The fixture
supplies synthetic camera and robot inputs to real ROS services.

For automatic selection, compare the same ranked window, submitted directed
targets, counts and final diagnostic across runs. The native planner may
produce different successful paths even with a fixed process seed. For each
measured set of attempts, feed its certified leg durations and refusals to
both pinned selection policies. Both must reproduce the
actual window and heading. Independently verify the minimum by rank,
duration and heading. Reverse the recorded winner and require rejection.
The manual checks still require exact direction across processes.
See plus-*/decision.json for the attempts and winner.
