from dataclasses import replace
import json
import os
from pathlib import Path
import subprocess
import time

from luggage_newton import inputs
from simulation_receipt import adjudicate, begin_run
from luggage_newton.assets import SCHEMA, require_release
from luggage_newton.session import exclusive_world
from luggage_sim_runtime.supervision import SessionBudget, failure_cause, run_driver, driver_facts


def operation_budget(args, survey_receipt, config):
    budget = SessionBudget.resolve(
        start=args.start, entry_survey_receipt=survey_receipt,
        box_count=args.box_count, driver_timeout_s=args.driver_timeout_s,
        preparation_budget_s=float(config['operation_prepare_budget_s']),
        execution_budget_s=float(config['operation_execution_budget_s']))
    if args.start and args.sim_pickup_truth and args.driver_timeout_s is None:
        return replace(budget, override_s=2 * budget.driver_s)
    return budget


def supervise_operation(launch, folder, args, env, budget, survey, manifest, record):
    from luggage_sim_runtime.driver_command import newton_driver_command
    from luggage_sim_runtime.startup_admission import run_after_controller_probe
    output = folder / 'operation'
    began = manifest['launch_monotonic_s']
    startup_deadline = began + budget.startup_s
    while not (output / 'arrival.json').is_file():
        if launch.poll() is not None:
            raise RuntimeError('BACKEND_EXIT_BEFORE_READY')
        if time.monotonic() >= startup_deadline:
            raise TimeoutError('GRAPH_STARTUP_TIMEOUT')
        time.sleep(.05)

    def admission(receipt):
        manifest['startup_admission'] = receipt
        (folder/'startup_admission.json').write_text(json.dumps(receipt, indent=2))
        record()

    def run():
        row = manifest['driver'] = {}
        command = newton_driver_command(output, start=args.start, engine=args.sim_engine, survey=survey,
                                        eval_declared_size=args.eval_declared_size,
                                        box_count=args.box_count)
        progress = folder/'steps.jsonl'
        last_size, last_change = 0, time.monotonic()
        ready = output/'driver/readiness.json'
        operation_deadline = startup_deadline + (budget.driver_s if args.start else 0.)

        def check_steps():
            nonlocal last_size, last_change
            if (folder/'failure.json').is_file():
                raise RuntimeError('BACKEND_FAILURE')
            if 'ready_monotonic_s' not in row:
                if ready.is_file():
                    row['ready_monotonic_s'] = json.loads(ready.read_bytes())['ready_monotonic_s']
                    row['startup_remaining_s'] = startup_deadline - row['ready_monotonic_s']
                    record()
                elif time.monotonic() >= startup_deadline:
                    raise TimeoutError('GRAPH_STARTUP_TIMEOUT')
            if args.start and 'ready_monotonic_s' in row and time.monotonic() >= row['ready_monotonic_s'] + budget.driver_s:
                raise TimeoutError('DRIVER_WALL_TIMEOUT')
            size = progress.stat().st_size if progress.exists() else 0
            if size != last_size:
                last_size, last_change = size, time.monotonic()
            elif time.monotonic() - last_change >= (30. if size else 120.):
                raise TimeoutError('PHYSICS_PROGRESS_TIMEOUT')

        return run_driver(command, output/'driver.log', launch, row,
                          operation_deadline - began, deadline=operation_deadline,
                          env=dict(env, ELFIN_SIM_READY_DEADLINE=str(startup_deadline)),
                          on_poll=check_steps, record=record)

    try:
        _, receipt = run_after_controller_probe(output/'startup/controller_manager', launch,
            deadline=startup_deadline, on_ready=run, on_admission=admission)
        if not receipt['ok']:
            manifest['first_failure'] = dict(stage='startup', code=receipt['reason'], monotonic_s=time.monotonic())
            raise RuntimeError(receipt['reason'])
        row = manifest['driver']
        if row['wait_stop_reason'] == 'client_deadline':
            raise TimeoutError('DRIVER_WALL_TIMEOUT')
        if row['wait_stop_reason'] != 'client_exit':
            raise RuntimeError('BACKEND_EXIT_DURING_DRIVER')
        path = output / 'driver/manifest.json'
        facts = json.loads(path.read_bytes()) if path.is_file() else {}
        result = driver_facts(facts, row['exit_code'], start=args.start)
        manifest['operation'] = result
        (folder/'operation.json').write_text(json.dumps(result, allow_nan=False))
        if result['status'] in ('INCOMPLETE', 'NATIVE_REFUSAL'):
            manifest['first_failure'] = dict(stage='driver', code=result['status'], detail=result['reason'])
    finally:
        (folder/'driver_terminal').touch()


def finish_run(folder, manifest, complete, limit, pidfile):
    if (folder/'lidar_frames.jsonl').exists():
        from chain_execution import lidar_profile
        manifest.update(lidar_profile(folder))
    failure = folder/'failure.json'
    if failure.exists():
        try:
            manifest['failure'] = json.loads(failure.read_bytes())
        except ValueError:
            manifest['missing'].append('incomplete worker failure report')
    cause = failure_cause(manifest)
    if cause:
        manifest['first_failure'] = cause
        manifest['outcome'] = {'INCOMPLETE': 'OPERATION_INCOMPLETE'}.get(cause['code'], cause['code'])
        return
    if (manifest.get('exit_code') != 0 or manifest.get('teardown_exit_code') != 0
            or manifest['missing'] or manifest['residuals_after'] or pidfile.exists()):
        manifest['outcome'] = 'SESSION_INCOMPLETE'
        return
    with (folder / 'steps.jsonl').open() as stream:
        count = sum(1 for _ in stream)
    manifest['steps'] = count
    if manifest['sensors'] == 'both':
        valid = 0 < count <= limit and manifest.get('operation', {}).get('status') == complete
    else:
        valid = count == limit
    if valid:
        outcome = complete
        if manifest.get('box_count', 1) > 1:
            # Name the sequence by what loaded, not the generic driver label.
            outcome = manifest.get('operation', {}).get('outcome') or complete
        manifest.update(outcome=outcome, capture_complete=True, replay_possible=True)
    else:
        manifest['outcome'] = 'OPERATION_INCOMPLETE'


def run(root, args, residuals, finish):
    folder = args.evidence.resolve()
    folder.mkdir(parents=True)
    pidfile = Path("/tmp/elfin_humble_sim.pid")
    source = (root/'.git').exists()
    stamp = root/'install/luggage_newton/share/luggage_newton/revision'
    installed_revision = stamp.read_text().strip() if stamp.is_file() else None
    revision = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=root, text=True).strip() if source else installed_revision
    profile = args.profile_config or root / "scripts/production/config/observed_cpp_vertical.yaml"
    mode = "entities" if args.newton_entities else "arm" if args.newton_arm else "clock"
    if args.newton_cycle:
        mode = "cycle"
    stage, complete = {
        "cycle": ("09", "CYCLE_CAPTURED"),
        "entities": ("09a", "ENTITY_SESSION_COMPLETE"),
        "arm": ("08c", "ARM_SESSION_COMPLETE"),
        "clock": ("08a", "CLOCK_ONLY_COMPLETE"),
    }[mode]
    if args.newton_sensors:
        stage, complete = {"camera": ("10", "RGBD_CAPTURED"), "lidar": ("11", "LIDAR_CAPTURED"),
                           "both": ("12", "DRIVER_COMPLETED" if args.start else "STARTUP_READY")}[args.newton_sensors]
    from luggage_perception.declared_size import INPUT_SOURCE
    if args.eval_declared_size:
        complete += '_DECLARED_SIZE'
    truth = getattr(args, 'sim_pickup_truth', False)
    source = 'simulation_truth' if truth else INPUT_SOURCE if args.eval_declared_size else 'measured'
    manifest = dict(run_id=begin_run(), size_source=source,
                    sensors=args.newton_sensors, start_authorized=args.start, engine=args.sim_engine,
                    runtime_audit=int(args.sim_engine == "newton"), asset_schema=SCHEMA, stage=stage,
                    revision=revision, started_ns=time.time_ns(),
                    box_count=args.box_count,
                    domain=args.domain, dt_ms=args.newton_dt_ms, steps=args.newton_clock_steps,
                    dirty=subprocess.check_output(["git", "status", "--porcelain"], cwd=root,
                                                  text=True).splitlines() if source else [],
                    reference="kamino-raw-v1" if args.newton_reference else None,
                    release=inputs.RELEASE, capture_complete=False, replay_possible=False,
                    missing=[], outcome="NOT_EVALUATED")

    def record():
        pending = folder / "manifest.tmp"
        pending.write_text(json.dumps(manifest, indent=2))
        pending.replace(folder / "manifest.json")

    record()
    with exclusive_world():
        launch = survey = survey_receipt = None
        stage = 'preflight'
        budget = SessionBudget.resolve()
        try:
            if residuals() or pidfile.exists():
                raise RuntimeError("simulation slot occupied")
            manifest.update(profile_sha256=inputs.digest(profile), build_sha256=inputs.digest(args.build_receipt))
            receipt = json.loads(args.build_receipt.read_bytes())
            if not installed_revision or not receipt.get("passed") or not receipt.get("newton") or receipt["revision"] != revision:
                raise ValueError("matching Newton build receipt required")
            if installed_revision != revision or inputs.runner_hashes(root) != receipt.get('newton_runner'):
                raise ValueError('NEWTON_RUNNER_MISMATCH')
            manifest['newton_assets_sha256'] = require_release(args.newton_assets, receipt.get('newton_assets_sha256'))
            bundle = inputs.bundle_root()
            if bundle is None:
                raise ValueError('NEWTON_RUNTIME_BUNDLE_REQUIRED')
            binding = receipt["newton"]
            inputs.verify_contact_config(root, binding)
            python = Path(binding["python"])
            if args.newton_arm and receipt.get("newton_control") != inputs.installed_control(root):
                raise ValueError("changed controller binaries or parameters")
            if binding != inputs.runtime(root, python):
                raise ValueError("Newton inputs changed since build")
            installed = Path(inputs.__file__).resolve().parent
            if not installed.is_relative_to(root / "install/luggage_newton"):
                raise ValueError(f"foreign ROS bridge {installed}")
            for source, sha in binding["sources"].items():
                if source.startswith("src/luggage_newton/") and inputs.digest(installed / Path(source).name) != sha:
                    raise ValueError(f"installed bridge mismatch {source}")
            if args.sim_engine == "newton" and inputs.check_kernel(bundle, python, args.newton_assets) != receipt.get('newton_kernels'):
                raise ValueError('NEWTON_KERNEL_MISMATCH')
            cmd = ["/usr/bin/python3", "-u", "-m", "luggage_newton.bridge", str(bundle), str(folder),
                   str(args.newton_assets.resolve()), str(python), str(args.newton_dt_ms),
                   str(args.newton_clock_steps), args.sim_engine, mode,
                   "record" if args.newton_reference else "off"]
            if args.newton_sensors:
                cmd.extend([args.newton_sensors, "start" if args.start else "observe"])
                if args.entry_survey_config:
                    survey = folder / 'input_entry_survey.json'
                    survey.write_bytes(args.entry_survey_config.read_bytes())
                    from luggage_sim_runtime.entry_survey import EntrySurveySettings
                    survey_receipt = dict(total_budget_s=EntrySurveySettings.from_record(
                        json.loads(survey.read_bytes())).total_budget_s)
                    manifest['survey_sha256'] = inputs.digest(survey)
                    cmd.append(str(survey))
                cmd.append(str(args.box_count))
            env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain), ROS_LOCALHOST_ONLY="1",
                       ELFIN_SIM_PICKUP_TRUTH='1' if truth else '0',
                       ELFIN_SIM_ASSETS=str(args.newton_assets.resolve()),
                       NEWTON_ASSETS_SHA256=manifest["newton_assets_sha256"])
            if args.newton_sensors:
                from luggage_newton.operation import resolved_configuration
                from luggage_description.operation_ratios import ratio_receipt
                config = resolved_configuration(profile, folder / 'operation',
                    eval_declared_size=args.eval_declared_size,
                    eval_placement_inset_m=args.eval_placement_inset_m,
                    attachment_config=getattr(args, 'newton_attachment_config', None),
                    min_support_ratio=args.min_support_ratio,
                    post_place_min_coverage_ratio=args.post_place_min_coverage_ratio)
                if inputs.digest(Path(config['scene_tf_config'])) != inputs.digest(args.newton_assets/'scene/scene_tf_deploy_update.yaml'):
                    raise ValueError('NEWTON_SCENE_CALIBRATION_MISMATCH')
                manifest.update(ratio_receipt(config))
                (folder / 'operation_profile.json').write_text(json.dumps(config.receipt(), indent=2))
                env['NEWTON_CONFIG_SHA256'] = config.digest
                manifest['operation_config_sha256'] = config.digest
                budget = operation_budget(args, survey_receipt, config)
            stage = 'backend'
            manifest.update(command=cmd, outcome='RUNNING', session_budget=budget.receipt(),
                            simulation_limit_s=args.newton_clock_steps * args.newton_dt_ms / 1000.)
            record()
            with (folder / "launch.log").open("x") as log:
                manifest["launch_monotonic_s"] = time.monotonic()
                launch = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, env=env,
                                          start_new_session=True, cwd=folder)
                with pidfile.open("x") as pid:
                    pid.write(str(launch.pid))
                manifest.update(pid=launch.pid)
                record()
                if args.newton_sensors == 'both':
                    stage = 'operation'
                    supervise_operation(launch, folder, args, env, budget, survey, manifest, record)
                    stage = 'backend_stop'
                    timeout = budget.graph_stop_s
                else:
                    timeout = 600 if args.newton_cycle else 300
                manifest['exit_code'] = launch.wait(timeout=timeout)
        except KeyboardInterrupt:
            manifest.setdefault('first_failure', dict(stage=stage, code='CANCELLED',
                                                     monotonic_s=time.monotonic()))
        except (OSError, ValueError, RuntimeError, KeyError, subprocess.SubprocessError) as exc:
            code = ('BACKEND_WALL_TIMEOUT' if isinstance(exc, subprocess.TimeoutExpired)
                    else str(exc) if isinstance(exc, TimeoutError)
                    else 'PREFLIGHT_REJECTED' if stage == 'preflight' else 'SESSION_ERROR')
            manifest.setdefault('first_failure', dict(stage=stage, code=code, detail=str(exc),
                                                     monotonic_s=time.monotonic()))
        finally:
            manifest['cleanup_monotonic_s'] = time.monotonic()
            finish(launch, pidfile, folder, manifest)
            if launch is not None:
                manifest['exit_code'] = launch.poll()
            manifest.update(finished_ns=time.time_ns(), finished_monotonic_s=time.monotonic(),
                            residuals_after=residuals())
            try:
                finish_run(folder, manifest, complete, args.newton_clock_steps, pidfile)
            except (OSError, ValueError, KeyError) as exc:
                manifest.update(outcome='INCOMPLETE_EVIDENCE', failure=str(exc))
            record()
    return adjudicate(folder, manifest, assets=args.newton_assets if args.eval_declared_size else None)
