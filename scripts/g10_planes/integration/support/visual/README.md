# R1948 placement inspection

From the integration worktree run the following commands with `survey` set to the S5 survey directory and `out` set to a new output directory.

```bash
mkdir "$out"
export PYTHONPATH="$PWD/scripts"
python3 -B -m g10_planes.integration.support.visual.export "$survey" "$out/R1948.html"
python3 -B -m pytest -p no:cacheprovider -q scripts/g10_planes/integration/support/visual/test_export.py
python3 -B -m g10_planes.integration.support.visual.check_browser "$out"
```

Open `R1948.html` locally. The file embeds 61,061 occupied voxels from R1948 and a 10 mm column grid. The box is an overlay so it stays visible through foreground walls. The colored underside is a projection onto its nominal bottom. Green means equal native column height. Orange indicates an unknown support column. The remaining blue cells have a known lower top. These categories do not establish load capacity or robot clearance.

Each pose shows the maximum-contact refusal from the S5 survey. The exporter checks both opposite yaws and the original automatic result before collapsing identical placements. It converts the original container coordinates into millimetres from the negative X and Y floor corner. Grid intersections use the true clipped area. The unknown column count stays separate from the area. No angle or position can be submitted to a robot.

The optional Firefox test opens the local file, exercises the controls, compares each of the 60 rendered footprint partitions against the archive, and writes screenshots. It uses the existing BiDi helper on loopback.
