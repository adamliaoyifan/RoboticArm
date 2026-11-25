# Fortress Ogre1 ray endpoint repair

Upstream: https://github.com/gazebosim/gz-rendering, tag
`ignition-rendering6_6.6.4`, commit
`9ee7e969f885dc75267404a01f1911bc511c94f1`, Apache-2.0.
The offline source archive contains the unmodified root files, `include/`,
`src/` and `ogre/`; `upstream_files.json` binds every file to its Git blob and
SHA-256. Other engines, examples and documentation are omitted. Configure
creates an empty documentation image directory required by upstream CMake;
it supplies no runtime data. Upstream changes are kept in `patches/last-ray.patch`
and `patches/startup-canvas.patch`.

The final horizontal ray previously sampled the preceding ray's range while
the sensor published its endpoint at the requested last angle. Clamp the
texture index without changing that angle. Clamp computed UV coordinates to
their mathematical [0,1] domain: roundoff at the final corner otherwise makes
the second-pass shader return a fixed 1m sentinel. This changes sensor
generation, not occupancy policy, sensor filtering, geometry or safety margins.

The internal second-pass stitching canvas must start hidden. Otherwise the
first physical scene render can see it as an obstacle before `Render()` hides
it at the end of the frame. The canvas is enabled only for the second pass.
Native three-frame controls at two sensor poses establish that the repaired
first frame equals subsequent frames, while those subsequent frames are
identical to the original renderer's steady frames. This startup repair does
not fix persistent planar sampling inaccuracies or establish the cause of a
historical packing refusal.

Build with colcon (production/build.py selects this directory explicitly).
The package installs both the pinned core and Ogre1 plugin under its own
`opt/ignition-rendering6` and supplies environment hooks. The distro core
searches its compiled-in plugin directory before environment plugin paths;
the paired core must also be loaded. Do not claim use from build success:
record the actual mapped core/plugin paths and hashes during native controls
and production readiness. Rebuild if relocating the install prefix, because
upstream embeds its resource and plugin directories.

Native qualification and failed candidate patches are preserved at
`docs/status/evidence/capacity_closure/20261125/g3_failure_review/`.
Use unchanged plane and raised-object fixtures, check real loaded identity,
first/last ray agreement, floor height, obstacle detection and unaffected
interior rays. A plane result does not qualify every renderer feature or
deployment LiDAR accuracy. Do not delete sensor points to obtain a passing
packing result. Retire this fork only after an upstream replacement passes
these controls and the affected production cycle.

Startup-canvas controls and rejected planar-precision prototypes are preserved
under `docs/status/evidence/capacity_closure/20261125/provenance_diagnostic/analysis/sensor_direction/`.
`qualify_canvas_control.py` checks both the original failing first-frame
controls and the repaired first/steady-frame invariants. The precision
prototypes are not part of this package; their failed global error gates must
not be reported as product qualification.
