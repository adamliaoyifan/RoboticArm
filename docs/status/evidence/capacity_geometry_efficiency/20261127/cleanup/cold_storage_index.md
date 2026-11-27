# Closed coverage1 cold storage

Five completed, non-current single-box PASS runs retain their complete original bag bytes in standard `.db3.zst` files. **Restore each `.db3` before historical rosbag/replay tools are used.** G7 and all original3 failure bags remain directly readable.

Original manifests, metadata, outcomes, references, timing and runtime boundaries were not edited. `cold_archive_ledger.jsonl` binds every original SHA256/size, compressed SHA256/size, streamed restored SHA256 and exact `restore_argv`; `deletion_ledger.jsonl` records retirement.

| Completed run | Bag files | Original allocated bytes | Cold allocated bytes |
|---|---:|---:|---:|
| `capacity_closure/20261125/attachment_generation/evaluation/coverage1` | 8 | 5889306624 | 377761792 |
| `capacity_closure/20261125/clock_generation/evaluation/coverage1` | 8 | 5318070272 | 366714880 |
| `capacity_closure/20261125/precision_generation/evaluation/coverage1` | 8 | 5376069632 | 372101120 |
| `capacity_closure/20261125/recovery_generation/evaluation/coverage1` | 8 | 5543723008 | 385150976 |
| `capacity_closure/20261125/renderer_generation/evaluation/coverage1` | 8 | 5040992256 | 370839552 |

Restore example (run from that `sensor_window` directory):

```sh
zstd -d -o sensor_window_0.db3 sensor_window_0.db3.zst
sha256sum sensor_window_0.db3
```

Compare the restored digest with `source.sha256` in the archive ledger. The tool refused overwrites and verified all40 restored streams before deleting any originals. The lossless archive is the complete byte stream, including SQLite layout; no message/window was sampled away.

Closed-run evidence: each run and driver manifest states `FULL_CYCLE_PASS`, `capture_complete=true`, `replay_possible=true`, with one completed box. The capacity monitor records each generation ending and the successor running; current G7 is a separate protected directory. Source/test path scan found no direct consumers of these five cold paths. Historical prose references remain valid provenance and now require restoration.

Original3 failures, native recorder replay controls, current baseline, current audits, and their required inputs are retained. No unresolved failure bag was retired.
