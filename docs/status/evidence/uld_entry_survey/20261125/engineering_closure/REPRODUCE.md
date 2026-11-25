# Engineering evidence reproduction

No command below starts simulation or changes a historical verdict. Repeated live runs are not reproduction of an archived case.

From the primary workspace, use absolute input/output paths because the installed production wrapper changes cwd. Existing output files/directories are intentionally not overwritten by most diagnostic scripts.

```bash
python3 docs/status/evidence/uld_entry_survey/20261125/engineering_closure/freeze_runtime03.py docs/status/evidence/uld_entry_survey/20261125/engineering_closure/freeze03.json
python3 docs/status/evidence/uld_entry_survey/20261125/engineering_closure/summarize.py
```

Full native map-page replay (choose a new output directory):

```bash
/home/adamliao/.cache/elfin-entry-ranked-20261125/scripts/production/run.sh python3 /home/adamliao/work/elfin_humble_ws/docs/status/evidence/uld_entry_survey/20261125/engineering_closure/analyze_survey.py /home/adamliao/work/elfin_humble_ws/docs/status/evidence/uld_entry_survey/20261125/engineering_closure/survey03 /tmp/entry-map-replay-new
```

Finite endpoint audit; controls run before evidence reads, revision219 is the survey final capture (post-failure revision226 is not substituted):

```bash
/home/adamliao/.cache/elfin-entry-ranked-20261125/scripts/production/run.sh python3 /home/adamliao/work/elfin_humble_ws/docs/status/evidence/uld_entry_survey/20261125/engineering_closure/audit_residual_views.py /home/adamliao/work/elfin_humble_ws/docs/status/evidence/uld_entry_survey/20261125/engineering_closure/survey03 /tmp/entry-residual-replay-new.json --revision 219
```

`plot_residual.py` regenerates the diagnostic PNG from stored map pages/derived arrays. `model_integrity.py` checks frozen simulator assets, not deployment authority; its output is deliberately exclusive. `profile_selector_old.py` and `profile_selector_new.py` preserve the earlier finite performance comparison, including the reconstructed-seed limitation; do not overwrite the saved outputs. Original exact live, rehearsal, build and installed-test commands/identities are recorded in command arrays, execution JSON, build receipts and installed logs.

The stream-hashed `manifest.sha256` binds the local raw evidence, including failed attempts. Raw bags remain local under this evidence root; the compact tracked archive contains summaries/scripts/hashes, not multi-GiB sensor bags. A copied compact archive without those raw bytes cannot be claimed as a self-contained replay dataset.

Installed regression reproduction is captured by `reproduce_installed_tests03.py`: run through the ranked-worktree production wrapper with an absolute script path. Choose a new output path in a copied invocation script; do not overwrite the saved case. It explicitly disables unrelated ROS launch plugin discovery, supplies test-fixture directories only, avoids source-root adding conftests, verifies the exact358 ID multiset and records122 loaded installed product modules. Earlier failed invocations remain in installed03_reproduction*; they are not successful regression evidence.
