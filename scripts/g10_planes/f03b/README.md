# OCC plane estimates

Call luggage_mapping.plane_hypothesis.estimate_plane with an F02 surface, its
MapVolume and a plane ID. Arrays use [y,x] indexing. Combine band_mask with
mask4 or mask8 to visualize the extended patch. Read z_container_m only on
mask4. Preserve conflict when displaying estimates. The original map remains
the authority for occupancy. The default 16-cell cap is the largest internal
hole on the R1948 original patches and is an offline experiment setting.

From the installed worktree follow G6 v3 VERIFICATION.md with ID=f03b.
The verifier uses bubblewrap to expose the checkpoint inputs and installations
to snapshot.py. score.py reads references only after the output has frozen.
Run bash replay.sh plane in a completed archive phase to rescore its files.
G6_REHEARSAL=1 allows a dirty overlay on G6_PARENT_ROOT for unscored trials.
RSS uses getrusage on systems lacking GNU time. Record concurrent workload,
power state, archive preflight and profiling separately before qualification.
