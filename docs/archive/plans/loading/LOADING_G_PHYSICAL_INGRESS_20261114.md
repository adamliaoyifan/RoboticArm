# G physical sensor ingress — generation 1

Parent LOADING-TOLERANCE-GO-20261113; subtask G-PHYSICAL-INGRESS;
owner eng/codex/gpt-6; depends G-DEPTH-TRANSACTION;
base/plan revision 5c4dfcaabf8c27e308384d5fcfbac7d9682ba349.

## Scope and algorithm boundary

Connect standard stationary/self-masked optical and LiDAR PointCloud2 streams
to the existing full-depth Store transaction. No simulator-specific perception
changes, fusion threshold, height crop, voxel quantization or margin adjustment.
ROS adapter decodes original layout, resolves acquisition-stamped TF, applies
RGB-D optical-Z versus LiDAR Euclidean configured range and preserves original
stamp/frame/modality. Original sensor origin transforms from zero, never a hit
centroid. Common upstream producers remain responsible for motion/self masking.
The adapter must not subscribe to raw topics in production composition.

Preserve optional UINT8 structure_terminal labels from the calibrated upstream
LiDAR producer: validated per-point aligned labels suppress only obstacle hits,
retaining measured free prefixes/terminal unknown band. Do not erase an arbitrary
voxel region or generate rays from missing returns. Unlabelled inputs use the
unchanged kernel. Transaction fingerprint includes labels. This is narrow measured
input support, not general perception tuning or identical O/G fusion math.

Keep ROS ownership in a focused ingress module, mathematics in a ROS-free module.
Mapper node declares explicit opt-in topic/frame and min/max parameters, freezes
actual policy into Store effective config, and installs ingress callbacks in its
map mutation callback group. No enabled topic by default in legacy G entry;
selected full-model composition will enable it in a subsequent integration task.
Config has no guessed range fallback: an enabled source requires explicit valid
bounds, copied from selected source configuration by launch. Acquisition reset
race or unavailable TF refuses without effects; no latest-TF fallback. Publish
bounded per-acquisition status containing counts, stamp/frame/epoch/revision,
reason and timing, not raw cloud dumps or guessed sensor accuracy.

## Finite acceptance matrix

One source and one installed focused campaign; no Gazebo scored run here.
1. Actual generated PointCloud2/CDR layouts: little/big endian, reordered XYZ,
   padded rows, optional valid/invalid/duplicate structure labels, truncated
   buffer and malformed XYZ. Decoded points and labels match explicit arrays;
   malformed payload produces no map write, no silent partial cloud.
2. Analytical range cases: RGB-D positive Z, LiDAR negative Z, equal min/max
   endpoints, nonfinite/zero/below/above range. Exact retained arrays/counts;
   no rounding to a guessed submillimetre grid.
3. Nontrivial proper rigid rotation/translation: exact transformed endpoints and
   transformed zero origin. Missing TF, wrong frame, zero stamp, malformed
   rotation, reset during lookup refuse with unchanged primary map/source.
4. Real Store through actual ingress callbacks: RGB-D and LiDAR same timestamp
   remain distinct; accepted source stamps/native grid/current immutable query
   update together. Retry no extra write. Legacy disabled configuration makes
   zero physical subscriptions. Native .01/.02/.05m interior/unknown/wall tests
   retained from preceding transaction component.
5. Structure label1 excludes only its measured hit; ordinary neighbouring return
   remains occupied; free prefix remains measured, behind return stays unknown.
   Invalid labels no mutation. Compare unlabelled old kernel buffers exactly.
6. Existing transaction/confirmation/lifecycle/depth/observer RGB-D/LiDAR tests
   all pass, no failures/errors/skips. Build production closure and run installed
   component gates; compare owned installed Python modules byte-for-byte.

AND over all finite cases; minimum one observation per listed condition (all
three native resolutions) or not_evaluated. No production reliability/speedup
claim, no G initialization or physical three-box success claim.

## Commands and evidence

Source tests use production ROS Python with explicit source paths inserted ahead
of qualified installed packages, then pytest focused modules and preceding
83-test matrix. Installed repeats remove those source insertions. Exact commands,
case counts, subprocess exits and JUnit recorded by an evidence runner before
execution. Build: scripts/production/build.sh --evidence
`docs/status/evidence/loading_tolerance_go/20261114/build72`.

Evidence root `docs/status/evidence/loading_tolerance_go/20261114/g_physical_ingress/`:
revision/foreign dirty baseline, fixtures/commands, unique logs/JUnit and failure
input CDRs plus TF/prepared arrays/outcomes, source/build/install receipts and
owned commit. Maximum512MiB excluding shared build closure archive. T0/T1 records
per analytical case; T2 malformed/negative inputs retained in fixtures/CDRs, no
whole-stream dumps. Preserve failed attempts before revision/rerun. No simulator
launch, controller effects or teardown required; all test process handles terminal.

## Remaining integration

Explicit-empty declaration/provenance and exclusive G/O full launch/driver still
need implementation, followed by full-model G floor/floor/stack and mixed-source
acceptance. Current source adapter requires actual measured acquisition; never
forge it for empty initialization. Parent goal stays active.
