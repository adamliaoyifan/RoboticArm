# Continuous support diagnostics

Bind SupportReporter(surface, volume, hypotheses, envelope) once per snapshot
and box height. Use F03B inputs and F04A with source=str(surface.source).
report(nominal, release=None, infer=True) accepts min/max XYZ in container
metres. The native field contains the horizontal support decision only.
Clearance is separate. Neither field authorizes placement. coverage(nominal,
plane_id) returns measured, four- and eight-connected ratios for prevalidated
windows. A positive inferred_gap_m means the predicted surface lies below the
box. Each plane's inferred gaps follow extra in row-major order. Local arrays
are YX, clipped to grid overlap. Coverage uses the entire requested footprint.

Follow G6 v3 VERIFICATION.md with ID=f04b. G6_REHEARSAL=1 enables unscored
overlays on G6_BASE_ROOT. The sandbox contains only the installed packages,
system libraries, checkpoint and two frame payloads. Recheck frozen outputs
with bash replay.sh support. RSS uses getrusage. Collect power, profiling and
overhead evidence separately before qualification.
