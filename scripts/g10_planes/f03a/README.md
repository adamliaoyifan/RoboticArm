# Livox replay

Build luggage_mapping, luggage_surface_geometry and uld_occ_observer in Release.
Use the four phases of verify.sh in the F03A v3 plan with G6_PARENT_ROOT and
G6_BASE_ROOT both pointing to clean B installations. The existing offline
plane_replay.sh --verify also runs the installed accumulator directly.

Surface takes already cropped container coordinates with floor-relative Z.
Use a separate instance for each immutable source, generation and receipt
selection. One update contains the complete acquisition, including its
livox_frame to container_link matrix. Identical float32 payloads and float64
transforms at the same stamp are idempotent. Conflicts raise ValueError.
Frames are retained in memory for this finite recording. Discard the instance
after removal, generation change or reset. Invalidation is terminal.

snapshot() returns the original eight channels in Y,X order (centroid XYZ,
vertical sigma in mm, peak and total counts, rival ratio, last update index).
evidence() adds peak distinct-frame counts, integer first/last nanoseconds
and a stamp-indexed transform table. The replay stores both in each NPZ.
Zero provenance indicates no repeated peak. A rival ratio of at least 0.4
marks ambiguous evidence excluded from the default planar segmentation.
Archive evidence has no live occupancy identity or write path.
