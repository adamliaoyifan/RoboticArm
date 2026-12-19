# Web Lite qualification

From a clean built D2 tree, run `bash scripts/g10_planes/integration/D2/verify.sh`.
Use the system Python, Humble, Node 26 and Firefox on the Orin. Supply
absolute paths for the primary workspace P, G7 prescan plan Q, T, GG (G),
X (passed D1), G10_FIVE (the historical pickup fixture), OUT (fresh), and
D1_CASES (D1 acceptance/rpc-1-X/run/native/preparation).

The legacy verifier preserves exit 2, its status file and all screenshots.
This means that R1948 geometry was evaluated and paired motion was missing.
A failed check returns 1. Neither result authorizes merging. The supplemental
tests run only after independently checking the legacy result. Inspect
run.log, the nested exits, browser/timing.csv and queue/result.json.

The browser runs T first and then D2. After one warmup it reverses the order
on even rounds. For each of five rounds and each of the two viewports, each
of the sixteen map and pose combinations gets a first exposure plus 31
page reads. Nonempty groups get 31 list selections. Page time includes
response decoding through the next frame. Highlight timing checks the
projected direction label and waits for the next frame. Keep the separate
HTTP times and compressed sizes. A second fixture presents the authenticated
F06F catalog and recorded success or refusal. Browser replay pairs a new
UI request ID with the archived request only after checking its catalog,
placement and six recorded segments. It measures the next visible clear
and the verified response through the frame with all six projected strokes.
The failure, delayed response, lost connection and expiry controls run on D2.

Every event must satisfy its absolute limit, including each compressed page.
Within a round, use the median of 31 samples to reduce frame scheduling
noise. For each group compare the median across the five rounds to 110%
of T. The repeated frames are a fixed regression workload, with no estimate
of live reliability. Queue timing separately exercises the Unix bridge
and the real session on CPU 6 with synthetic acquisition and solver inputs.
The five startup cases use a simulated graph. No hardware, execution or
real sensor latency is qualified.
