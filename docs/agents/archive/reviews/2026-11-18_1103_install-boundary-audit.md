# 2026-11-18 -- Current colcon installation boundary

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Current production package install rules copy code, executables and resources,
but colcon alone does not create a self-contained runtime distribution. This
was a read-only audit of existing artifacts, not a fresh build or certification.

- `scripts/production/build.py` builds the selected package dependency closure
  into `install-production/`, explicitly disables symlink installation, and
  prunes only the relocated Python modules declared in the module layout.
  Plain colcon does not run that post-build cleanup.
- Existing `install-production/` has two internal documentation links, zero
  external links and zero broken links. Existing legacy `install/` has 2,182
  external links, of which 149 are broken. These counts describe current disk
  state and do not predict a clean future build.
- The installed-runtime checker imported modules and checked executables and
  resources: 261 checks, 252 passed, nine `SOURCE_INSTALL_MISMATCH` failures.
  Current source changes therefore have not all reached the production prefix.
  The nine exact paths and installed hashes are retained in the result JSON.
- Semantic simulation requires a separately deployed frozen Python dependency
  prefix (`torch`, `ultralytics`, CUDA libraries); `sim_world.launch.py` admits
  it using `DEPLOYED.json`. `scripts/st09_i/deploy_python_deps.sh` deploys it;
  colcon does not install it. Current workspace `pydeps-frozen/` exists.
- `scripts/production/` build/runtime/evaluation tools are repository tooling,
  not installed ROS executables. ROS Humble, system libraries and device/runtime
  dependencies also remain outside the package install prefix. Environment
  setup is still required; `run.sh` performs ROS and production local setup.
- YOLO weights and CLIP vendor data have package installation rules; YOLO's
  rule is conditional on the checkpoint existing before configuration. Both
  the source checkpoint and current installed copy exist.

No build, dependency deployment, install repair, launch or simulation was run.
No inference of full runtime readiness follows from the 252 passing checks.
To qualify a build-only deployment, first define the package/dependency/tool
boundary, then test the resulting artifact without access to source/build
directories and with all required external dependencies explicitly supplied.

## Pointers

- `docs/status/evidence/install_boundary_audit/20261118/audit.json`
- `docs/status/evidence/install_boundary_audit/20261118/check_install.json`
- `scripts/production/build.py`
- `scripts/production/check_install.py`
- `scripts/production/simulation.py`
- `scripts/st09_i/deploy_python_deps.sh`
- `src/luggage_gazebo/launch/sim_world.launch.py`
- `src/luggage_perception/CMakeLists.txt`
