# C2 measured pickup regression

Run from a clean C2 root with its own Humble Release install. Set P to the primary archive, C to the installed C1 tree, T to the installed G7 test tree and OUT to a new absolute directory. Use system Python.

```bash
bash scripts/g10_planes/integration/C2/verify.sh
```

The wire test uses the original opt-in assertion with real segmenter, filter and detector endpoints. The segmenter publishes generated label masks using its stub backend. This does not exercise a camera or a trained network. Keep this test separate from the detector session to avoid extra publishers on the same topics.

Each pair uses the pinned five-frame replay and the original 12 detector lifecycles on localhost domain 171. The session clock starts immediately before the final cloud publish. It stops at the existing test's DetectionFrame capture before CDR output. This includes the input link and excludes any subsequent output transport. Generations 3 and 6 exercise a small target and a missing mask. Other cancelled work must emit no frame. The original test measures shutdown with pending work.

Run 0 warms both installs. Compare the next five runs by frame and order for replay, and by mode, transport, worker and generation for sessions. Reject different workloads, invalid timings or medians above 110% of T. Preserve each run and compare the join tests before and after switching back to C1. A green run covers only this replay and the synthetic detector sessions.

Use CPU 6 alone for both session processes. In a T-only diagnostic, two repetitions of the four affected modes differed by over 10% in 10 of 24 input pairs with CPUs 6 and 7 allowed. The finish worker changed processors during 8 of 40 sampled non-missing inputs. On CPU 6 alone, 0 of 24 pairs exceeded that spread and all sampled worker boundaries read 2201600 kHz. This limits scheduling variation in the harness and makes no assertion about multicore performance. Replay retains its original CPUs 6 and 7. Keep the failed two-CPU run separate and rerun both sides from warm-up after changing the harness.
