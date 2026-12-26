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

## Inspect the entrance and compare suction points

Use the Release environment and frozen paths from the G7 entry plan, section 1 of RUN.md.
The exporter reads the E3B diagnostics, the controlled two-box trial, the E1B summary and its ten tool traces.
It runs offline and generates a standalone HTML file.

```bash
root="$evidence/entry-execution-20261226"
mkdir "$out/new-view"
/usr/bin/python3 -B -m g10_planes.integration.support.visual.entry \
    "$survey" "$root/E3B/score" "$root/E1B/score/offsets" "$CE/reach_near.json" \
    "$out/new-view/R1948.html"
```

Open **现场入口** to inspect WDH at 405 mm from the entrance. The yellow edge in the locator marks the opening.
The transparent box starts at the candidate bottom. Cyan cells meet the nominal bottom height.
Gold cells are up to 20 mm lower. Both count toward a proposal. Only independently proved contact can count toward the 60% load-bearing threshold.
A fully observed empty column counts as lower even within 20 mm of the floor. It cannot nominate a plane.
A column with no occupied top and incomplete coverage stays unknown. Both views use the archived occupancy to distinguish them.
The field requests all failed admission.

Select a box and one of eight headings or **自动摘要**. The position menu lists the recorded examples for that request.
A request without a qualifying entrance window shows **入口范围外**.
**取件前** switches the suction hypothesis on the original +H face. The box stays fixed.
The two WDH directions have opposite local W offsets toward the same side of the container.
An inverse solution at release certifies only that pose.
**双箱缺证** and **双箱正例** show separate controlled evidence, including the gap between the two supporting boxes.

## Verify both files in Firefox

Use a fresh output directory. The tests generate both pages and independent cell references.
Only the browser driver needs access to the user site for aiohttp.
Set `ENTRY_INPUT` to another frozen directory with the same E1B and E3B layout to replay a different copy.
To replay a corrected field report against unchanged controls, set `ENTRY_FIELD` to its `entry.json` for pytest or pass `--field-path` to the exporter.

```bash
export ENTRY_OUT="$out"
/usr/bin/python3 -B -m pytest -p no:cacheprovider -q --tb=short \
    "$runroot/visual/test_export.py" "$runroot/visual/test_entry_view.py" --junitxml="$out/E4.xml"
env -u PYTHONNOUSERSITE PYTHONPATH="$PWD/scripts" /usr/bin/python3 -B \
    -m g10_planes.integration.support.visual.check_browser "$out/new-view"
```

The checker opens the sibling archive and the directed page at 1440 × 900 and 390 × 844.
It records the colors painted on the footprint chart and compares every clipped cell with the independent references.
Each page folder receives partition hashes. The directed folder also receives screenshots.

Generate one archive with the original baseline and another with the direct parent using the first export command above.
Pass their folders to the separate timing run.

```bash
env -u PYTHONNOUSERSITE PYTHONPATH="$PWD/scripts" /usr/bin/python3 -B \
    -m g10_planes.integration.support.visual.time_entry "$out" "$base_view" "$parent_view"
```

The driver warms each page once and alternates order for five timed rounds.
It waits for fonts and two animation frames, checks the visible result and records `times.json` and `timing-summary.json`.
The two archives must carry identical input data. The median for the updated archive must stay within 110% of each reference.
Both candidate pages must open in five seconds and switch in 500 ms on every timed round.
