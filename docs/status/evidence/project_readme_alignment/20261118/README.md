# README alignment evidence

Source baseline and original dirty state: `baseline.json`. Original target bytes
are in `before.tar.gz`; hashes are checked before AST comparison. No unrelated
dirty source is part of this task's implementation.

Reproduce from the workspace root using the existing production prefix for ROS
dependencies/package-prefix lookup:

```bash
scripts/production/run.sh /usr/bin/python3 docs/status/evidence/project_readme_alignment/20261118/verify.py
bash scripts/check_agent_contract.sh
```

The checker explicitly selects source package shares and source Python modules.
It constructs launch descriptions and resolves arguments but executes only
DeclareLaunchArgument actions; no ROS nodes, motion or simulator start. Selected
existing unit tests: 4 passed, 32 deselected. Third-party pytest plugin autoload
is disabled to keep this an ordinary isolated unit check.

`verification.json` binds changed target and authority-input hashes. Checks cover
new local navigation, original input bytes, unchanged executable AST excluding
docstrings, profile/default/CLI precedence, active-scene height, and the documented
offline geometry export. `resolved_cases.json`, `profile_tests.xml` and
`geometry.yaml` preserve intermediate results. Output was redirected from the
documentation's /tmp example to this directory to avoid overwriting user files.

`attempts/` preserves two verification-harness failures: underlay-only prefix
lookup, then launch_testing autoload collecting unrelated fixture-dependent
tests. Both occurred offline, started no nodes and changed no product source.
The corrected environment and plugin selection are explicit above.

Documentation/AST checks do not certify installed bytes, full-chain runtime,
physical geometry, sensor qualification or onboarding speed. No runtime behaviour
or public function names were changed. Discussion remains a proposal.
