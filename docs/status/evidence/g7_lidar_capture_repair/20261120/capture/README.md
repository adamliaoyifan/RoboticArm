# G7 capture unit evidence

This is the capture implementation unit of the already claimed G7-REPAIR
lineage. The parent owns the role note, final commit, production build/install
checks and evaluator dispatch. No live simulation was started by this unit.

Direct archived observations are in `archive_reproduction.json`. G6's real
product error remains `RuntimeError:PREPARE:SEARCH_INCOMPLETE`; the driver added
`failure_post_window_incomplete` and `observer_window_dropped_records`.
Canonical bag inspection passed its sensor-window gate, while the driver's
observer archive stored 268,435,426 bytes and dropped 522 records. The observer
itself received hundreds of messages during the hold; its progress journal
counted one stamp per required topic. Those are distinct boundaries.

The old source establishes synchronous gzip and flush work under the capture
lock, and all subscriptions sharing the default mutually exclusive callback
group. The old progress consumer assigned the latest clock callback value to
sensor messages. The precise historical scheduling and GIL timings were not
captured; the source coupling and observed disagreement do not establish those
missing timings.

`replay_archive.py` verifies original CDR hashes and replays actual source
stamps. Holding the clock callback value fixed reproduces the old one-sample
collapse exactly. Source stamping reveals genuine historical observer gaps of
1.914–2.112 seconds around trigger, so the old archive correctly stays
incomplete. Its canonical bag had required-topic maximum gaps at most .323
seconds. The new logic does not waive those observer gaps. A preliminary replay
assertion expecting PASS was disproved by these data; the durable replay result
records the actual negative outcome.

`measure_archive_window.py` selects the source simulation interval
185879000000..200879000000 ns, with each available topic edge bracket and the
static TF blocks. Header stamps, receipt `input_stamp_ns` and the mask-status
message's explicit `stamp=` field supply source identities. Some earliest
pre-window brackets were already absent from G6, and are explicitly false in
`source_window_sizing.json`. This is a measured storage witness over preserved
bytes; it is not complete historical window evidence.

The selected unit has 390,114,917 raw pre bytes and 512,226,401 raw bytes total.
The new worker writes 107,798,181 gzip bytes plus 941,450 index bytes, with zero
drops/evictions, peak owned raw bytes 469,884,582 and 2,949 peak records. The
unchanged driver caps of 512 MiB raw memory and 256 MiB terminal compressed
data accommodate that measured unit. This does not guarantee an unmeasured
profile or source rate. The actual worker replay is in
`archive_writer_window/`; its summary predates the final addition of
`writer_active`/`immutable`, so those fields are qualified by the final controls
instead of being retroactively inserted into the older replay summary.

Callbacks now admit immutable serialized bytes only; the owned worker performs
compression and storage without holding the admission lock. Per-stream callback
groups and an independent clock group prevent serialization/storage from
sharing the former exclusive callback boundary. Progress reads exact sensor
stamps and starts no earlier than the latest observed sensor/clock boundary.
Missing topic, missing clock, clock reset, stopped source stamps and actual
source gaps still refuse. Every topic retains its own pre-window left bracket.

The raw queue includes the record currently being compressed: 512 MiB per
active driver owner, 65,536 records, maximum 32 MiB per record. The compressed
stream cap is unchanged (256/384/768 MiB by existing workload/flag); the index
has its own 16 MiB cap. Compression workspace, Python metadata and ROS/DDS
message storage are additional to owned raw bytes; these are not a total RSS
claim. Queue/memory, single-record, disk, index, write error and drain timeout
have explicit failure reasons. Close waits at most 10 seconds per owner. A
still-active writer is always `complete=false`, `immutable=false`,
`writer_active=true`; its files must not be treated as frozen. A later clean
join can make them immutable but cannot erase the timeout failure.

Earlier operation/release exploration capture retains its existing folder and
stream semantics. Before that stream starts, `fork_window` reserves a second
rolling terminal ring with shared immutable bytes and an independent bound.
Terminal capture uses `<earlier_folder>_terminal`; both summaries/drops remain
in completeness. At most two owners are active in a box: therefore up to 1 GiB
owned raw admission allowance, plus compression/ROS/Python overhead. The
additional terminal data cap is 256 MiB plus a 16 MiB index; original stream
budgets remain unchanged. The main single-box coverage command has no early
trigger and needs only one owner. This repair does not declare prolonged early
operation capture unbounded or silently forgive its original overflow.

`source_ready_pytest.log` reports 108 passed, zero failures/errors/skips, in
2.08 seconds. `verification.json` records the exact command and source hashes.
The final controls include real ROS nodes, a four-thread executor and actual
registered driver callbacks, while compression deliberately waits in its
worker. Actual `hold_failure_capture` completes five source simulation seconds
inside its two-second control wall budget. Both ordinary and early-operation
owners are exercised; original control artifacts are preserved in
`native_controls/`. Selected-acquisition controls, ownership closure and
primary product-error preservation are included. These are source-package
controls with installed ROS dependencies; the parent owns final installed
package tests and build identity.

Earlier collection failures and test-port adaptation failures remain in the
preceding logs. They are not included in the final 108-pass result. The parent
will freeze the final integrated collector identity; no historical verdict was
rewritten.
