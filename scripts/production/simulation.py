#!/usr/bin/env python3
"""Own one exclusive observed-operation Gazebo rehearsal/cycle and its capture.

Run through production/run.sh. --start explicitly authorizes one simulated
operation; otherwise only startup readiness is checked. Never stops foreign sims.
"""
import argparse
import hashlib
from datetime import datetime
import json
import math
import os
from pathlib import Path
from workspace_layout import production_path
import signal
import subprocess
import tarfile
import time

from ament_index_python.packages import get_package_share_directory
from suction_input_evidence import configure_capture, configure_capture_limits, audit_selected_inputs
from depth_dropout_diagnostic import (configure_fixture, validate_fixture_options,
    validate_fixture_binding, record_fixture_audit)


ROOT = Path(__file__).resolve().parents[2]

# Aggregate g7 traffic filled512MiB after only8.3 simulation seconds. Keep the
# existing topics: they serve selected-input and measured-source consumers.
SENSOR_SNAPSHOT_CACHE_BYTES = 2*1024**3


def drop_empty_log(path):
    """A child that wrote nothing does not leave a log file."""
    path = Path(path)
    if path.is_file() and path.stat().st_size == 0:
        path.unlink()


def sensor_recorder_command(folder, topics):
    """One bounded native circular recorder; snapshots never authorize motion."""
    return ['ros2','bag','record','--snapshot-mode','--max-cache-size',
        str(SENSOR_SNAPSHOT_CACHE_BYTES),'--use-sim-time',
        '--output',str(Path(folder)/'sensor_window'),*topics]


def residuals():
    processes = subprocess.check_output(['ps','-eo','pid=,ppid=,args='],text=True)
    found = []
    for row in processes.splitlines():
        parts = row.strip().split(None,2)
        if len(parts)!=3 or int(parts[0])==os.getpid():continue
        command = parts[2]
        # Match executable forms, not a caller shell quoting this check.
        if command.startswith(('/bin/bash -c','bash -c','/bin/sh -c')):continue
        if ('/parameter_bridge ' in command or command.startswith('ign gazebo ')
                or command.startswith('gz sim ') or 'ruby /usr/bin/ign gazebo ' in command):
            found.append(row.strip())
    return found


def stop(process,timeout=15.,*,signal_group=True):
    if process is None:return
    if process.poll() is None:
        if signal_group:os.killpg(process.pid,signal.SIGINT)
        else:process.send_signal(signal.SIGINT)
        try:process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid,signal.SIGTERM)
            process.wait(timeout=5.)


def client_command(run_dir, evidence, *, start=False, three_box=False,
                   failure_hold_s=25., prepick_replans=0, view_poses=None, pickup_recovery_config=None,
                   box_count=1, map_initialization='declared-empty', verified_empty_record=None,
                   entry_survey_config=None, entry_survey_only=False, safe_skip=False, safe_skip_control=None,
                   eval_declared_size=False, first_placement_task=None):
    """One actual installed driver, with motion authorized only by start."""
    command=['ros2','run','luggage_gazebo','joint_operation_sim_driver.py',
             '--run-dir',str(run_dir),'--evidence',str(evidence)]
    if map_initialization not in ('declared-empty', 'observed-only', 'verified-empty'):
        raise ValueError('UNSUPPORTED_MAP_INITIALIZATION')
    if (map_initialization == 'verified-empty') != bool(verified_empty_record):
        raise ValueError('VERIFIED_EMPTY_MODE_AND_RECORD_REQUIRED_TOGETHER')
    command.extend(['--map-initialization', map_initialization])
    if verified_empty_record:
        command.extend(['--verified-empty-record', str(verified_empty_record)])
    if entry_survey_config:
        if map_initialization not in ('observed-only', 'verified-empty'):
            raise ValueError('ENTRY_SURVEY_REQUIRES_OBSERVED_OR_VERIFIED_MAP')
        command.extend(['--entry-survey-config', str(entry_survey_config)])
    if entry_survey_only:
        if not entry_survey_config or not start or three_box or box_count != 1:
            raise ValueError('ENTRY_SURVEY_ONLY_OPTIONS_INVALID')
        command.append('--entry-survey-only')
    if start:
        command.append('--start')
        if safe_skip:command.append('--safe-skip')
        if safe_skip_control:command.extend(['--safe-skip-control',safe_skip_control])
        if three_box:command.append('--three-box')
        elif box_count != 1:command.extend(['--box-count',str(box_count)])
        if first_placement_task and not entry_survey_only:
            command.extend(['--first-placement-task', first_placement_task])
        if eval_declared_size:command.append('--eval-declared-size')
        if pickup_recovery_config:
            command.extend(['--pickup-recovery-config',str(pickup_recovery_config)])
        command.extend(['--failure-hold-s',str(failure_hold_s),
                        '--prepick-replans',str(prepick_replans)])
    if view_poses:command.extend(['--view-poses',str(view_poses)])
    return command


def freeze_pickup_recovery_config(source, folder):
    """Validate explicit policy once; driver consumes the exact archived bytes."""
    from luggage_planning.joint_operation.pickup_recovery import PickupRecoverySettings
    raw=Path(source).read_bytes()
    settings=PickupRecoverySettings.from_record(json.loads(raw))
    frozen=Path(folder)/'input_pickup_recovery.json'
    with frozen.open('xb') as stream:stream.write(raw)
    return frozen, dict(source=str(Path(source).resolve()),file=frozen.name,
        sha256=hashlib.sha256(raw).hexdigest(),max_extra_view_motions=settings.max_extra_view_motions,
        total_recovery_budget_s=settings.total_recovery_budget_s)


def client_timeout_s(*, start=False, three_box=False, prepick_replans=0, recovery_receipt=None,
                     box_count=1, driver_timeout_s=None, entry_survey_receipt=None,
                     preparation_budget_s=300., execution_budget_s=600.):
    # Diagnostic action budgets, not a production latency requirement.
    if driver_timeout_s is not None:
        if not math.isfinite(driver_timeout_s) or driver_timeout_s <= 0:
            raise ValueError("FINITE_POSITIVE_DRIVER_TIMEOUT_REQUIRED")
        if start:return driver_timeout_s
    if any(not math.isfinite(value) or value <= 0 for value in
           (preparation_budget_s, execution_budget_s)):
        raise ValueError('FINITE_POSITIVE_OPERATION_BUDGETS_REQUIRED')
    recovery = (recovery_receipt['total_recovery_budget_s'] if recovery_receipt and
                recovery_receipt['max_extra_view_motions'] > 0 else 0.)
    survey = entry_survey_receipt['total_budget_s'] if entry_survey_receipt else 0.
    return survey+(3 if three_box else box_count)*(preparation_budget_s+execution_budget_s+(preparation_budget_s+350.)*prepick_replans+recovery) if start else 180.


def freeze_entry_survey_config(source, folder):
    from luggage_gazebo.entry_survey import EntrySurveySettings
    raw = Path(source).read_bytes()
    settings = EntrySurveySettings.from_record(json.loads(raw))
    frozen = Path(folder)/'input_entry_survey.json'
    frozen.write_bytes(raw)
    return frozen, dict(path=str(frozen), sha256=hashlib.sha256(raw).hexdigest(),
                        total_budget_s=settings.total_budget_s, max_views=settings.max_views)


def final_result(manifest, client_result, *, start, three_box, box_count=1, entry_survey_only=False, driver=None,
                 declared_size=False):
    """Execution, evidence capture and teardown have independent failure facts."""
    result=client_result or int(bool(manifest.get('exception') or not manifest['capture_complete']))
    if manifest['residuals_after']:return 'TEARDOWN_INCOMPLETE',result or 1
    success=('THREE_BOX_PASS' if three_box else 'FULL_CYCLE_PASS') if start else 'STARTUP_READY'
    if start and not three_box and box_count > 1:
        success='TWO_BOX_PASS' if box_count==2 else 'BOX_LIMIT_REACHED'
    if entry_survey_only:
        success = 'ENTRY_SURVEY_COMPLETE'
    if start and not entry_survey_only and driver and driver.get('outcome')=='BOX_SEQUENCE_PROCESSED_WITH_SKIPS':
        from luggage_planning.joint_operation.box_ledger import BoxLedger,BoxReceipt
        try:
            raw=driver['arrival_ledger']
            ledger=BoxLedger()
            for arrival in raw['arrivals']:ledger.present(arrival['arrival_id'],arrival['index'])
            for receipt in raw['receipts']:ledger.record(BoxReceipt(**receipt))
            report=ledger.report()
            if (report['presented']!=box_count or report['processed']!=box_count or report['fault']
                    or not report['skipped'] or report['loaded_indices']!=[b['index'] for b in driver['completed_boxes']]):
                raise ValueError('INCOMPLETE_SEQUENCE_RECEIPTS')
            success='BOX_SEQUENCE_PROCESSED_WITH_SKIPS'
        except (KeyError,ValueError,TypeError):
            result=result or 1
    if driver and driver.get('diagnostic_skip_control'):
        success='SAFE_SKIP_CONTROL_COMPLETE'
    # A declared-size run planned with privileged ground truth: keep its label
    # distinct so it can never be quoted as a measured-size result.
    if declared_size and start:
        success+='_DECLARED_SIZE'
    return (success if result==0 else 'INCOMPLETE'),result



def wait_owned_client(client, launch, metrics, physics, deadline, *, on_poll=None):
    """Observe owned process boundaries under the unchanged driver deadline."""
    while True:
        if on_poll is not None:on_poll()
        if client.poll() is not None:return 'client_exit'
        if launch.poll() is not None:return 'launch_exit'
        if time.monotonic()>=deadline:return 'client_deadline'
        if metrics.poll() is not None:return 'runtime_metrics_exit'
        if physics is not None and physics.poll() is not None:return 'reference_exit'
        time.sleep(.2)


def finish_failure_window(folder, manifest):
    """Actual CLI verdict; missing/short windows veto parent capture."""
    command=['/usr/bin/python3',str(ROOT/'scripts/production/failure_window.py'),
             '--run',str(folder),'--output',str(folder/'failure_window.json')]
    manifest['failure_window_command']=command
    try:
        checked=subprocess.run(command,capture_output=True,text=True,timeout=60.)
        (folder/'failure_window.log').write_text(checked.stdout+'\n'+checked.stderr)
        manifest['failure_window']=json.loads((folder/'failure_window.json').read_text())
        if checked.returncode!=0 or manifest['failure_window']['verdict'] not in ('PASS','not_evaluated'):
            manifest['missing'].append('required failure sensor window')
    except (OSError,ValueError,KeyError,subprocess.TimeoutExpired) as error:
        manifest['missing'].append('failure sensor window audit: '+str(error))


def finish_reference_capture(folder, manifest, process_exit_code):
    """Consume the official audit verdict; missing reference bytes veto capture."""
    # Same official audit command used by healthy/negative CLI controls.
    audit_command=['/usr/bin/python3',str(ROOT/'scripts/production/reference_capture_audit.py'),
        '--run',str(folder),'--process-exit-code',str(process_exit_code),
        '--output',str(folder/'reference_audit.json')]
    manifest['reference_audit_command']=audit_command
    try:
        audit=subprocess.run(audit_command,capture_output=True,text=True,timeout=30.)
        (folder/'reference_audit.log').write_text(audit.stdout+'\n'+audit.stderr)
        manifest['reference_audit']=json.loads((folder/'reference_audit.json').read_text())
        if audit.returncode!=0 or not manifest['reference_audit']['complete']:
            raise ValueError('REFERENCE_AUDIT_INCOMPLETE')
    except (OSError,ValueError,KeyError,subprocess.TimeoutExpired) as error:
        manifest['capture_complete']=False
        manifest['missing'].append('physical reference: '+str(error))


def finish_lidar_evidence(folder, manifest, *, consumer='prepare', allow_priors=False):
    """Require measured LiDAR lineage for explicitly selected fused cases."""
    command=['/usr/bin/python3',str(ROOT/'scripts/production/lidar_evidence.py'),
             '--run',str(folder),'--output',str(folder/'lidar_evidence.json')]
    if consumer != 'prepare':
        command.extend(['--consumer',consumer])
    if allow_priors:
        command.append('--allow-priors')
    manifest['lidar_evidence_command']=command
    try:
        checked=subprocess.run(command,capture_output=True,text=True,timeout=180.)
        (folder/'lidar_evidence.log').write_text(checked.stdout+'\n'+checked.stderr)
        report=json.loads((folder/'lidar_evidence.json').read_text())
        manifest['lidar_evidence']=report
        if (checked.returncode!=0 or report.get('complete') is not True
                or report.get('verdict')!='PASS' or report.get('reasons')):
            raise ValueError('LIDAR_EVIDENCE_INCOMPLETE')
    except (OSError,ValueError,KeyError,subprocess.TimeoutExpired) as error:
        manifest['capture_complete']=False
        manifest['missing'].append('measured LiDAR evidence: '+str(error))


def runtime_metrics_ready(health, expected_libraries):
    """Alive is insufficient: prove received data and actual native loading."""
    if health.get('errors') or health.get('last_sim_ns') is None:
        return False
    if health.get('counts',{}).get('joints',0)<1:
        return False
    loaded=health.get('loaded_control_libraries',{})
    required={str(path) for path in expected_libraries
              if Path(path).name in ('libign_ros2_control-system.so','libgz_hardware_plugins.so')
              or Path(path).name.startswith(('libignition-rendering6.so.',
                                            'libignition-rendering6-ogre.so.',
                                            'libignition-sensors6-gpu_lidar.so.'))}
    return (required <= set(loaded) and
            all(path in expected_libraries and expected_libraries[path]==digest
                for path,digest in loaded.items()))


DETECTOR_DIAGNOSIS_TOPICS = ['/luggage/perception/detection_frame','/luggage/semantic/mask',
    '/luggage/semantic/instance_mask','/luggage/semantic/yolo_detections',
    '/semantic_segmenter/stats_json','/luggage_detector/stream_stats_json',
    '/luggage_detector/diagnostics_json']


def sensor_capture_topics(*, detector_inputs=False, observation_sources='rgbd', detector_diagnosis=False):
    if observation_sources not in ('rgbd', 'lidar', 'rgbd_lidar'):
        raise ValueError('observation_sources must be rgbd, lidar or rgbd_lidar')
    topics=['/camera/color/image_raw','/camera/depth/image_raw','/camera/depth/camera_info',
        '/luggage/preprocessed/camera/color/image','/luggage/preprocessed/camera/depth/image',
        '/luggage/preprocessed/camera/depth/camera_info','/tf','/tf_static','/joint_states',
        '/uld_occ_observer/receipts','/uld_occ_observer/validity','/luggage/suction_top_domain_v2',
        '/cargo_map/physical_input_status','/luggage/cargo_map/validity',
        '/luggage/observation/status','/luggage/observation/self_mask_status','/clock']
    if observation_sources in ('lidar', 'rgbd_lidar'):
        topics.extend(['/livox/lidar',
            '/luggage/observation/lidar_points', '/luggage/observation/optical_points',
            '/luggage/observation/optical_points_unmasked',
            '/luggage/observation/lidar_status'])
    if detector_inputs:
        topics.extend(['/luggage/perception/detection_frame','/luggage/semantic/mask',
            '/luggage/semantic/instance_mask','/luggage/semantic/yolo_detections',
            '/luggage/semantic/cargo_points_untracked','/luggage/semantic/cargo_points',
            '/luggage/preprocessed/camera/color/camera_info',
            '/semantic_segmenter/stats_json'])
    if detector_diagnosis:
        # Enough to replay a refused detection: region inputs, YOLO output and the
        # detector's own per-frame reasons. No cargo point clouds.
        topics.extend(topic for topic in DETECTOR_DIAGNOSIS_TOPICS if topic not in topics)
    return topics


def finish_owned_launch(launch, pidfile, folder, manifest):
    """Finalize sensor evidence only after its launch owner has terminated."""
    try:
        if launch is not None:
            teardown=subprocess.run([str(ROOT/'scripts/stop_sim.sh'),'--owned-pgid',str(launch.pid),
                '--pidfile',str(pidfile)],capture_output=True,text=True,timeout=45.)
            (folder/'teardown.log').write_text(teardown.stdout+teardown.stderr)
            manifest['teardown_exit_code']=teardown.returncode
            try:launch.wait(timeout=5.)
            except subprocess.TimeoutExpired:manifest['missing'].append('launch terminal result')
    finally:
        record_fixture_audit(manifest, folder)


def flush_sensor_snapshot(node, *, timeout_s=15.):
    """Flush through the existing discovery participant, not a short-lived CLI."""
    from rclpy.executors import SingleThreadedExecutor
    from rosbag2_interfaces.srv import Snapshot
    client=node.create_client(Snapshot,'/rosbag2_recorder/snapshot')
    executor=SingleThreadedExecutor(context=node.context)
    executor.add_node(node)
    started=time.monotonic()
    try:
        if not client.wait_for_service(timeout_sec=min(5.,timeout_s)):
            return dict(success=False,reason='SNAPSHOT_SERVICE_UNAVAILABLE')
        future=client.call_async(Snapshot.Request())
        while not future.done() and time.monotonic()-started < timeout_s:
            executor.spin_once(timeout_sec=min(.1,max(0.,timeout_s-(time.monotonic()-started))))
        if not future.done():return dict(success=False,reason='SNAPSHOT_RESPONSE_TIMEOUT')
        return dict(success=bool(future.result().success),reason='SNAPSHOT_RESPONSE',
                    elapsed_s=time.monotonic()-started)
    finally:
        executor.remove_node(node)
        executor.shutdown(timeout_sec=1.)
        node.destroy_client(client)


def simulation_launch_command(profile, run_dir, semantic_deps, occupancy_backend,
                              observation_sources=None, eval_declared_size=False, *,
                              position_ranker=None, policy_weights=None, preload_world=None):
    if occupancy_backend not in ('observer', 'grid_g'):
        raise ValueError('occupancy_backend must be observer or grid_g')
    if observation_sources is not None and observation_sources not in ('rgbd', 'lidar', 'rgbd_lidar'):
        raise ValueError('observation_sources must be rgbd, lidar or rgbd_lidar')
    command = ['ros2','launch','luggage_gazebo','sim_world.launch.py',
        'profile_config:='+str(profile),'operation_run_dir:='+str(run_dir),
        'semantic_pydeps_dir:='+str(semantic_deps),'occupancy_backend:='+occupancy_backend]
    if observation_sources is not None:
        command.append('operation_o_sources:='+observation_sources)
    if eval_declared_size:
        command.append('eval_declared_size:=true')
    if position_ranker is not None:
        command.append('operation_position_ranker:=' + position_ranker)
    if policy_weights:
        command.append('operation_policy_weights:=' + policy_weights)
    if preload_world:
        command.append('preload_world:=' + str(preload_world))
    return command


def decision_destination(run, configured, campaign, enabled):
    """CampaignStorage forbids an active writer in a sibling directory."""
    run = run.resolve()
    if enabled:
        if configured or campaign:
            raise ValueError('AMBIGUOUS_POSITION_RECORDING_DESTINATION')
        return run/'position_decisions'
    if not configured:
        return None
    target = Path(configured).resolve()
    if target == run or (target.is_relative_to(run.parent) and not target.is_relative_to(run)):
        raise ValueError('POSITION_DECISIONS_WOULD_WRITE_CAMPAIGN_SIBLING')
    return target


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--evidence',required=True,type=Path)
    parser.add_argument('--semantic-deps',required=True,type=Path)
    parser.add_argument('--build-receipt',required=True,type=Path)
    parser.add_argument('--start',action='store_true')
    parser.add_argument('--map-initialization', choices=('declared-empty', 'observed-only', 'verified-empty'),
                        default='observed-only', help='Explicit installed-driver map initialization policy')
    parser.add_argument('--verified-empty-record', type=Path, help='Deployment-sourced partial survey record; requires verified-empty mode')
    parser.add_argument('--three-box',action='store_true',help='Three autonomous observed placements; requires --start')
    parser.add_argument('--preload-case', type=Path,
                        help='G1 C2 layout selector for observed-only V2 survey or two-box run')
    parser.add_argument('--stack14-case', choices=tuple('ABCDEFG'),
                        help='Private Stack14 preloaded world for observed-only V2 survey or 1-2 measured jobs')
    parser.add_argument('--stack14-dynamic', action='store_true',
                        help='Use dynamic Stack14 bodies with the same mass and inertia as static fixtures')
    parser.add_argument('--safe-skip-control',choices=('prepick','held-return','held-binding-refusal'))
    parser.add_argument('--safe-skip',action='store_true',help='Shared safe removal/recovery protocol; faults retain ownership and stop.')
    parser.add_argument('--box-count',type=int,default=1,help='Autonomous cycles, 1..64; reaching the cap does not prove capacity')
    parser.add_argument('--driver-timeout-s',type=float,
        help='Explicit campaign driver wall allowance; leaves per-request and readiness budgets unchanged')
    parser.add_argument('--case-disk-limit-gib',type=int,choices=range(1,129))
    parser.add_argument('--campaign-disk-limit-gib',type=int,default=128,choices=range(1,385))
    parser.add_argument('--boundary-resource-stop',action='store_true')
    parser.add_argument('--profile-config',type=Path,help='Explicit frozen launch profile (e.g. mixed capacity workload)')
    parser.add_argument('--record-position-decisions', action='store_true',
                        help='Keep a bounded decision journal inside this simulation run')
    parser.add_argument('--position-ranker', choices=('native', 'learned', 'hybrid'))
    parser.add_argument('--policy-weights', help='Absolute model.safetensors path for learned or hybrid ordering')
    parser.add_argument('--failure-hold-s',default=25.,type=float)
    parser.add_argument('--prepick-replans',default=0,type=int,choices=(0,1,2))
    parser.add_argument('--capture-physics',action='store_true',help='Separate offline poses/contact ledger')
    parser.add_argument('--capture-suction-inputs',action='store_true',
        help='Optional exact selected depth/TF/top inputs for offline perception replay')
    parser.add_argument('--capture-detector-diagnosis',action='store_true',
        help='Record detector region inputs (label/instance masks, YOLO boxes) and detector statistics in the '
             'sensor snapshots, to replay a refused detection offline')
    parser.add_argument('--view-poses',type=Path,help='Explicit model/scene-bound diagnostic observation goals')
    parser.add_argument('--entry-survey-config',type=Path,
        help='Once-per-empty-ULD survey policy: v1 full coverage; v2 measured partial map before Prepare')
    parser.add_argument('--entry-survey-only',action='store_true',help='Unscored survey; stop before spawn/Prepare')
    parser.add_argument('--pickup-recovery-config',type=Path,
        help='Explicit count/time/sampling/association policy; archived and forwarded only to started driver')
    parser.add_argument('--depth-dropout-fixture',type=Path,
        help='Explicit model-bound simulated depth fault; requires --start and --capture-suction-inputs')
    parser.add_argument('--domain',default=7,type=int)
    parser.add_argument('--occupancy-backend',default='observer',choices=('observer','grid_g'))
    parser.add_argument('--observation-sources',choices=('rgbd','lidar','rgbd_lidar'),
        help='Override existing map input selection; omitted uses the installed profile')
    parser.add_argument('--eval-declared-size',action='store_true',
        help='Evaluation fixture: perception emits the spawner\'s declared size instead of the measured '
             'one (launch argument eval_declared_size); requires --start and the outcome is suffixed '
             '_DECLARED_SIZE')
    args = parser.parse_args()
    from luggage_gazebo.skip_diagnostic import require_control_options
    from luggage_planning.joint_operation.collection_diagnostics import diagnostic_roots
    try:
        campaign, configured = diagnostic_roots()
        decisions = decision_destination(args.evidence, configured, campaign, args.record_position_decisions)
    except ValueError as error:
        parser.error(str(error))
    try:require_control_options(args.safe_skip_control,start=args.start,safe_skip=args.safe_skip,box_count=args.box_count,three_box=args.three_box)
    except ValueError as error:parser.error(str(error))
    if args.entry_survey_only and (not args.start or not args.entry_survey_config or args.three_box or args.box_count != 1):
        parser.error('entry-survey-only requires start and survey config, with no multi-box workload')
    if args.stack14_dynamic and not args.stack14_case:
        parser.error('--stack14-dynamic requires --stack14-case')
    if args.stack14_case and args.preload_case:
        parser.error('--stack14-case and --preload-case are exclusive')
    if args.eval_declared_size and not args.start:
        parser.error('--eval-declared-size requires --start')
    if (args.map_initialization == 'verified-empty') != bool(args.verified_empty_record):
        parser.error('--verified-empty-record and verified-empty mode are required together')
    if args.map_initialization in ('observed-only', 'verified-empty') and args.occupancy_backend != 'observer':
        parser.error('--map-initialization observed-only requires --occupancy-backend observer')
    if args.entry_survey_config:
        if args.map_initialization == 'declared-empty' or args.view_poses:
            parser.error('entry survey requires observed/verified initialization and owns its initial views')
    if args.three_box and not args.start:parser.error('--three-box requires --start')
    if not 1 <= args.box_count <= 64:parser.error('--box-count must be 1..64')
    if args.three_box and args.box_count!=1:parser.error('--three-box sets its own count')
    if args.box_count>1 and not args.start:parser.error('--box-count requires --start')
    if args.driver_timeout_s is not None:
        if not args.start:parser.error('--driver-timeout-s requires --start')
        try:client_timeout_s(start=True,driver_timeout_s=args.driver_timeout_s)
        except ValueError as error:parser.error(str(error))
    try:
        validate_fixture_options(enabled=args.depth_dropout_fixture is not None,
            start=args.start, capture_suction_inputs=args.capture_suction_inputs)
    except ValueError as error:
        parser.error(str(error))
    if not 0 < args.failure_hold_s <= 60:parser.error('failure hold must be within (0,60] seconds')
    folder = args.evidence.resolve()
    folder.mkdir(parents=True,exist_ok=False)
    env = dict(os.environ,ROS_DOMAIN_ID=str(args.domain),ROS_LOCALHOST_ONLY='1',
               ELFIN_STARTUP_EVIDENCE_DIR=str(folder/'startup'),
               IGN_PARTITION='loading_'+str(os.getpid())+'_'+str(time.time_ns()))
    if decisions:
        env['ELFIN_POSITION_DECISIONS'] = str(decisions)
    if args.capture_physics:env['ELFIN_BOX_CONTACT_TOPIC']='/loading/eval_contacts'
    suction_capture = configure_capture(env, folder, enabled=args.capture_suction_inputs)
    manifest = dict(started_at=datetime.now().astimezone().isoformat(),start_authorized=args.start,
        started_monotonic_ns=time.monotonic_ns(),
        revision=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        dirty=subprocess.check_output(['git','status','--porcelain'],cwd=ROOT,text=True).splitlines(),
        environment={key:env.get(key) for key in ('ROS_DOMAIN_ID','AMENT_PREFIX_PATH','PYTHONPATH')},
        capture_complete=False,replay_possible=False,stages=[],missing=[],
        suction_input_capture=suction_capture)
    if decisions:
        manifest['position_decisions'] = str(decisions)
    manifest['observation_sources_override'] = args.observation_sources
    manifest['size_source'] = 'eval_perfect_geometry' if args.eval_declared_size else 'measured'
    def write():
        (folder/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    write()
    # Freeze and check the effective consumer before dependencies, discovery or
    # Gazebo. A declared-empty map cannot pass the selected measured-LiDAR judge.
    # Preserve that refusal instead of completing a physical cycle first.
    from capture_contract import evaluate as evaluate_capture_contract
    import yaml
    try:
        source_profile = (args.profile_config.resolve() if args.profile_config else
            Path(get_package_share_directory('luggage_gazebo'))/'config/joint_operation.profile.yaml')
        profile = folder/'input_profile.yaml'
        profile.write_bytes(source_profile.read_bytes())
        manifest['profile_source'] = str(source_profile)
        manifest['profile_sha256'] = hashlib.sha256(profile.read_bytes()).hexdigest()
        admission = evaluate_capture_contract(profile, observation_sources=args.observation_sources,
            map_initialization=args.map_initialization, start=args.start)
        manifest['capture_contract'] = admission
        if admission['verdict'] != 'PASS':
            raise ValueError(admission['reasons'][0])
        if args.stack14_case and admission['selected_sources'] != 'lidar':
            raise ValueError('STACK14_REQUIRES_LIDAR_ONLY_OCC')
        profile_runtime = yaml.safe_load(profile.read_text()).get('runtime',{})
        from luggage_planning.joint_operation.vertical_policy import resolve_runtime_policy
        policy = resolve_runtime_policy(profile_runtime)
        if policy is not None:
            manifest['vertical_policy'] = dict(
                source=str(profile_runtime.get('operation_vertical_policy_file') or '').strip() or 'builtin_adaptive',
                digest=policy.digest, **policy.as_dict())
        composed = str(profile_runtime.get('pickup_in_process', False)).lower() == 'true'
        manifest['pickup'] = {
            'mode': profile_runtime.get('pickup_mode', 'continuous'),
            'executables': (['pickup_pipeline_node.py'] if composed else [
                'sensor_preprocessor_node.py', 'semantic_segmenter_node.py',
                'semantic_point_filter_node.py', 'luggage_detector_node.py']),
            'compatibility_outputs': True,
        }
    except (OSError,ValueError,TypeError) as error:
        manifest.update(outcome='CAPTURE_CONTRACT_REFUSED',nodes_started=0,
            exception=type(error).__name__+':'+str(error),capture_complete=True,replay_possible=True)
        write();return 2
    from luggage_planning.deploy.ranker_launch import ranker_binding, simulation_ranker
    try:
        selection = simulation_ranker(profile, args.position_ranker, args.policy_weights)
        binding = ranker_binding(selection)
        if binding:
            manifest['position_ranking'] = binding
    except (OSError, ValueError, TypeError) as error:
        manifest.update(outcome='POSITION_RANKER_REFUSED', nodes_started=0,
            exception=type(error).__name__+':'+str(error),capture_complete=True,replay_possible=True)
        write()
        print(manifest['exception'])
        return 2
    write()
    try:
        manifest['depth_dropout_fixture'] = configure_fixture(env, folder, args.depth_dropout_fixture)
    except (OSError, ValueError, TypeError, KeyError) as error:
        manifest.update(outcome='INVALID_DEPTH_DROPOUT_CONFIG',nodes_started=0,
            exception=type(error).__name__+':'+str(error),capture_complete=True,replay_possible=True)
        write();return 2
    verified_input = None
    if args.verified_empty_record:
        from luggage_mapping.verified_empty import VerifiedEmptyRegion
        try:
            verified_bytes = args.verified_empty_record.read_bytes()
            VerifiedEmptyRegion.from_record(json.loads(verified_bytes))
            verified_input = folder/'verified_empty_input.json'
            verified_input.write_bytes(verified_bytes)
            manifest['verified_empty_record'] = dict(path=str(verified_input),
                sha256=hashlib.sha256(verified_input.read_bytes()).hexdigest())
        except (OSError, ValueError, TypeError, KeyError) as error:
            manifest.update(outcome='INVALID_VERIFIED_EMPTY_RECORD', nodes_started=0,
                exception=type(error).__name__+':'+str(error), capture_complete=True, replay_possible=True)
            write();return 2
    recovery_input=None
    if args.pickup_recovery_config:
        try:
            recovery_input,manifest['pickup_recovery_config']=freeze_pickup_recovery_config(
                args.pickup_recovery_config,folder)
        except (OSError,ValueError,TypeError,KeyError) as error:
            manifest.update(outcome='INVALID_PICKUP_RECOVERY_CONFIG',nodes_started=0,
                exception=type(error).__name__+':'+str(error),capture_complete=True,replay_possible=True)
            write();return 2
        write()
    if args.capture_suction_inputs:
        try:
            manifest['suction_input_capture']['configuration']=configure_capture_limits(env,folder,
                box_count=3 if args.three_box else args.box_count,
                extra_views=manifest.get('pickup_recovery_config',{}).get('max_extra_view_motions',0),
                prepick_replans=args.prepick_replans,
                local_pickup=composed and manifest['pickup']['mode'] == 'event')
        except (OSError,ValueError,TypeError,KeyError) as error:
            manifest.update(outcome='INVALID_SUCTION_CAPTURE_CONFIG',nodes_started=0,
                exception=type(error).__name__+':'+str(error),capture_complete=True,replay_possible=True)
            write();return 2
        write()
    survey_input = None
    if args.entry_survey_config:
        try:
            survey_input, manifest['entry_survey_config'] = freeze_entry_survey_config(args.entry_survey_config, folder)
            if recovery_input:
                from luggage_planning.joint_operation.pickup_recovery import PickupRecoverySettings
                recovery = PickupRecoverySettings.from_record(json.loads(recovery_input.read_bytes()))
                if recovery.max_container_view_jobs:
                    raise ValueError('ENTRY_SURVEY_REQUIRES_ZERO_REACTIVE_CONTAINER_VIEWS')
        except (OSError, ValueError, TypeError, KeyError) as error:
            manifest.update(outcome='INVALID_ENTRY_SURVEY_CONFIG', nodes_started=0,
                exception=type(error).__name__+':'+str(error), capture_complete=True, replay_possible=True)
            write();return 2
        write()
    preload = {}
    if args.preload_case or args.stack14_case:
        allowed_box_counts = (1, 2) if args.stack14_case else (2,)
        try:
            if (args.map_initialization != 'observed-only' or args.occupancy_backend != 'observer'
                    or args.eval_declared_size or args.three_box or not args.start
                    or (not args.entry_survey_only and args.box_count not in allowed_box_counts)
                    or not survey_input or json.loads(survey_input.read_bytes())['schema'] != 'uld_entry_survey_v2'):
                raise ValueError('PRELOAD_REQUIRES_OBSERVED_V2_SURVEY_OR_TWO_BOX')
            if args.stack14_case:
                from luggage_gazebo.stack14_preload import freeze_stack14
                config = ROOT / 'scripts/production/config'
                preload = freeze_stack14(config / f'stack14_{args.stack14_case.lower()}.json',
                                          config / 'stack14_fixture.json', profile,
                                          folder / 'preload', dynamic=args.stack14_dynamic)
            else:
                from luggage_gazebo.preload import freeze_preload
                preload = freeze_preload(args.preload_case, ROOT/'research/packing_newton/fixtures/manifest.json',
                                         profile, folder/'preload')
        except (OSError, ValueError, TypeError, KeyError, IndexError) as error:
            manifest.update(outcome='PRELOAD_REFUSED', nodes_started=0,
                            exception=type(error).__name__+':'+str(error), capture_complete=True, replay_possible=True)
            write()
            print(manifest['exception'])
            return 2
        manifest['stack14_case' if args.stack14_case else 'preload_case'] = preload
        write()
    view_input=None
    if args.view_poses:
        view_input=folder/'input_view_poses.json'
        view_input.write_bytes(args.view_poses.read_bytes())
        manifest['view_poses_source']=str(args.view_poses.resolve())
        write()
    occupied = residuals()
    if occupied:
        manifest.update(outcome='QUEUED_FOREIGN_SIM',foreign_processes=occupied,capture_complete=True,
                        replay_possible=True,nodes_started=0)
        write();print('Simulation slot occupied; no stack started. '+str(folder));return 75
    if not (args.semantic_deps/'DEPLOYED.json').is_file():
        manifest.update(outcome='DEPENDENCY_PREFIX_MISSING',nodes_started=0,capture_complete=True,
                        replay_possible=True)
        write();return 2
    # Preserve source bytes, including pre-existing shared untracked runtime
    # modules. A dirty hash alone is not a replay artifact.
    suffixes={'.py','.cpp','.h','.hpp','.yaml','.yml','.json','.xml','.msg','.srv',
              '.action','.xacro','.srdf','.sh','.stl','.STL','.dae','.obj','.npz','.sdf','.dsv'}
    receipt=json.loads(args.build_receipt.read_text())
    if not receipt.get('passed'):
        raise ValueError('PASSING_PRODUCTION_BUILD_RECEIPT_REQUIRED')
    changed=[name for name,digest in receipt['source_after'].items()
        if not (ROOT/name).is_file() or hashlib.sha256((ROOT/name).read_bytes()).hexdigest()!=digest]
    if changed:
        manifest.update(outcome='SOURCE_CHANGED_SINCE_BUILD',changed=changed);write();return 2
    manifest['build_receipt']=str(args.build_receipt.resolve())
    (folder/'build_receipt.json').write_text(json.dumps(receipt,indent=2)+'\n')
    with tarfile.open(folder/'runtime_sources.tar.gz','w:gz') as archive:
        bases=[ROOT/row.split()[1] for row in receipt['packages']]+[ROOT/'scripts/production']
        for base in bases:
            for path in sorted(base.rglob('*')):
                if (path.is_file() and path.suffix in suffixes and
                        not {'__pycache__','.pytest_cache','.git'} & set(path.parts)):
                    archive.add(path,arcname=str(path.relative_to(ROOT)),recursive=False)
    manifest['source_archive']='runtime_sources.tar.gz'
    write()
    pidfile = Path('/tmp/elfin_humble_sim.pid')
    if pidfile.exists():
        manifest.update(outcome='PIDFILE_REQUIRES_OWNER_REVIEW',pidfile=pidfile.read_text())
        write();return 75
    # One persistent discovery probe, no repeated ros2 CLI graph polling.
    import rclpy
    os.environ.update(ROS_DOMAIN_ID=str(args.domain),ROS_LOCALHOST_ONLY='1')
    rclpy.init()
    probe=rclpy.create_node('operation_simulation_exclusivity_probe')
    until=time.monotonic()+2.
    while time.monotonic()<until:rclpy.spin_once(probe,timeout_sec=.1)
    prior_clock=probe.count_publishers('/clock')
    if prior_clock:
        manifest.update(outcome='PRIOR_CLOCK_PUBLISHER',prior_clock_publishers=prior_clock)
        write();probe.destroy_node();rclpy.shutdown();return 75
    operation_budgets=dict(
        preparation_budget_s=float(profile_runtime.get('operation_prepare_budget_s',300.)),
        execution_budget_s=float(profile_runtime.get('operation_execution_budget_s',600.)))
    manifest['operation_budgets']=operation_budgets
    command=simulation_launch_command(profile,folder/'runtime',args.semantic_deps,
                                     args.occupancy_backend,args.observation_sources,
                                     eval_declared_size=args.eval_declared_size,
                                     position_ranker=args.position_ranker, policy_weights=args.policy_weights,
                                     preload_world=preload.get('world'))
    manifest['launch_command']=command
    write()
    manifest.update(ign_partition=env['IGN_PARTITION'],three_box=args.three_box,
                    box_count=3 if args.three_box else args.box_count,
                    eval_contact_topic=env.get('ELFIN_BOX_CONTACT_TOPIC',''))
    launch=bag=client=physics=metrics=None
    metrics_log=None
    result=1
    try:
        with (folder/'launch.log').open('w') as log:
            startup_deadline=time.monotonic()+180.
            launch=subprocess.Popen(command,env=env,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            pidfile.write_text(str(launch.pid)+'\n')
            manifest['launch_pid']=launch.pid
            write()
            # A passive, independently spinning observer retains full joint and
            # FJT feedback traces while this orchestration thread waits. The
            # readiness probe itself is intentionally not a second executor.
            metrics_command=['/usr/bin/python3',str(ROOT/'scripts/production/runtime_metrics.py'),
                '--output',str(folder/'metrics'),'--launch-pid',str(launch.pid),
                '--run-root',str(folder),'--disk-limit-gib',
                str(args.case_disk_limit_gib or (32 if args.box_count>1 else 8)),
                '--campaign-disk-limit-gib',str(args.campaign_disk_limit_gib)]
            if args.boundary_resource_stop:metrics_command.append('--boundary-resource-stop')
            manifest['metrics_command']=metrics_command
            write()
            metrics_log=(folder/'metrics.log').open('w')
            metrics=subprocess.Popen(metrics_command,env=env,stdout=metrics_log,
                                     stderr=subprocess.STDOUT,start_new_session=True)
            # Launch materializes the model/owner identity before starting nodes.
            # A client cannot read that identity until the file is complete.
            config_ready=False
            config_deadline=time.monotonic()+45.
            while launch.poll() is None and time.monotonic()<config_deadline:
                try:
                    resolved=json.loads((folder/'runtime/launch.json').read_text())
                    config_ready=resolved.get('pipeline')=='joint_operation'
                except (FileNotFoundError,json.JSONDecodeError):
                    pass
                if config_ready:break
                time.sleep(.1)
            manifest['configuration_ready']=config_ready
            write()
            if not config_ready:raise RuntimeError('LAUNCH_CONFIGURATION_NOT_READY')
            if resolved.get('position_ranking', {}) != binding:
                raise RuntimeError('POSITION_RANKER_LAUNCH_BINDING_CHANGED')
            if manifest['depth_dropout_fixture'] is not None:
                validate_fixture_binding(manifest['depth_dropout_fixture'], resolved)
            actual_sources=resolved['observer_inputs']['selected']
            manifest['observation_sources_resolved']=actual_sources
            topics=sensor_capture_topics(detector_inputs=manifest['depth_dropout_fixture'] is not None,
                                         observation_sources=actual_sources,
                                         detector_diagnosis=args.capture_detector_diagnosis)
            bag_command=sensor_recorder_command(folder, topics)
            # rosbag2_cpp owns producer and consumer buffers; the CLI cap is
            # per buffer, not a process RSS bound. Initial observations (survey
            # views plus return) join preflight, one failure and final snapshot.
            initial_snapshots = manifest['entry_survey_config']['max_views']+1 if survey_input else 4
            # Each skipped arrival freezes one original failure window. Keep
            # the existing preflight, terminal and final allocations as well.
            skip_snapshots = (3 if args.three_box else args.box_count) if args.safe_skip else 0
            maximum_snapshots = initial_snapshots+3+skip_snapshots
            collection_enabled=bool(os.environ.get('ELFIN_PLACEMENT_COLLECTION'))
            if collection_enabled:
                # One prehistory + at most five shared release/failure windows + final.
                maximum_snapshots=7
                if survey_input or actual_sources!='rgbd' or args.safe_skip or resolved['map_owner']['backend']!='observer':
                    raise ValueError('COLLECTION_PROFILE_REQUIRES_RGBD_NO_SURVEY_NO_SKIP')
            manifest['sensor_snapshot_budget']=dict(
                cache_bytes_per_buffer=SENSOR_SNAPSHOT_CACHE_BYTES,
                native_buffer_count=2,
                native_payload_bytes_max=2*SENSOR_SNAPSHOT_CACHE_BYTES,
                maximum_snapshots=maximum_snapshots,
                maximum_skip_snapshots=skip_snapshots,
                retained_payload_bytes_max=maximum_snapshots*SENSOR_SNAPSHOT_CACHE_BYTES,
                excludes='DDS/allocator/node memory and SQLite/index overhead')
            manifest['bag_command']=bag_command
            write()
            with (folder/'bag.log').open('w') as baglog:
                bag=subprocess.Popen(bag_command,env=env,stdout=baglog,stderr=subprocess.STDOUT,start_new_session=True)
                def run_client(name,start=False):
                    nonlocal client
                    command=client_command(folder/'runtime',folder/name,start=start,
                        three_box=args.three_box,failure_hold_s=args.failure_hold_s,
                        prepick_replans=args.prepick_replans,view_poses=view_input,pickup_recovery_config=recovery_input,
                        box_count=args.box_count,map_initialization=args.map_initialization,verified_empty_record=verified_input,
                        entry_survey_config=survey_input,entry_survey_only=args.entry_survey_only and start,safe_skip=args.safe_skip,safe_skip_control=args.safe_skip_control,
                        eval_declared_size=args.eval_declared_size, first_placement_task=preload.get('first_task'))
                    row=dict(stage=name,command=command,begin=time.monotonic())
                    manifest['stages'].append(row)
                    write()
                    with (folder/(name+'.log')).open('w') as output:
                        client=subprocess.Popen(command,env=env,stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
                        row['wall_budget_s']=client_timeout_s(start=start,
                            three_box=args.three_box,prepick_replans=args.prepick_replans,
                            recovery_receipt=manifest.get('pickup_recovery_config'),box_count=args.box_count,
                            driver_timeout_s=args.driver_timeout_s,entry_survey_receipt=manifest.get('entry_survey_config'),**operation_budgets)
                        write()
                        deadline=time.monotonic()+row['wall_budget_s']
                        if not start:deadline=min(deadline,startup_deadline)
                        from failure_window import FailureSnapshots
                        event_snapshots=[0]
                        def event_flush():
                            if collection_enabled and event_snapshots[0]>=5:
                                return dict(success=False,reason='COLLECTION_EVENT_SNAPSHOT_CAP')
                            event_snapshots[0]+=1
                            return flush_sensor_snapshot(probe)
                        failure_snapshots=FailureSnapshots(folder,event_flush) if start else None
                        from collection_capture import ReleaseSnapshots
                        release_snapshots=ReleaseSnapshots(folder,event_flush) if start and collection_enabled else None
                        last_release_poll=[0.]
                        from observation_snapshots import ObservationSnapshots
                        observation_snapshots=(ObservationSnapshots(folder,lambda:flush_sensor_snapshot(probe),
                            max_snapshots=initial_snapshots)
                            if start and (survey_input or actual_sources in ('lidar','rgbd_lidar')) else None)
                        def poll_capture():
                            if failure_snapshots is not None:failure_snapshots.poll()
                            if observation_snapshots is not None:observation_snapshots.poll()
                            if release_snapshots is not None and time.monotonic()-last_release_poll[0]>=1.:
                                last_release_poll[0]=time.monotonic();release_snapshots.poll()
                        row['wait_stop_reason']=wait_owned_client(client,launch,metrics,physics,deadline,
                            on_poll=poll_capture if start else None)
                        if release_snapshots is not None:
                            manifest['release_snapshots']=release_snapshots.finish()
                            manifest['collection_event_snapshot_calls']=event_snapshots[0]
                            if not manifest['release_snapshots']['complete']:
                                manifest['missing'].append('release sensor windows')
                        if observation_snapshots is not None:
                            manifest['observation_snapshots']=observation_snapshots.finish()
                            if not manifest['observation_snapshots']['complete']:
                                manifest['missing'].append('initial observation snapshots')
                        if row['wait_stop_reason']=='runtime_metrics_exit':
                            manifest['missing'].append('passive runtime metrics stopped before client')
                        elif row['wait_stop_reason']=='reference_exit':
                            manifest['missing'].append('physical reference stopped before client')
                        if client.poll() is None:stop(client)
                    row.update(exit_code=client.returncode,elapsed_s=time.monotonic()-row['begin'])
                    write();return client.returncode
                result=run_client('readiness')
                if result == 0 and collection_enabled:
                    from collection_capture import capture_graph_contract
                    manifest['collection_graph_contract']=capture_graph_contract(
                        probe,topics,folder/'capture_contract.json',inactive_topics={
                            '/cargo_map/physical_input_status':'grid_g-only publisher; observer driver reads /uld_occ_observer/receipts',
                            '/luggage/cargo_map/validity':'grid_g-only map publisher; observer uses its own validity'})
                    write()
                if result == 0 and args.start:
                    from capture_readiness import wait_capture_history
                    history_deadline=min(startup_deadline,time.monotonic()+90.)
                    manifest['capture_readiness']=wait_capture_history(probe,folder,
                        lambda:flush_sensor_snapshot(probe,timeout_s=max(0.,
                            min(15.,history_deadline-time.monotonic()))),
                        deadline=history_deadline,
                        diagnostic_flush=lambda:flush_sensor_snapshot(probe,timeout_s=15.),
                        alive=lambda:all(child is None or child.poll() is None
                                         for child in (launch,bag,metrics)))
                    write()
                    if not manifest['capture_readiness']['complete']:
                        raise RuntimeError(manifest['capture_readiness']['reason'])
                def run_ready_work():
                    nonlocal physics
                    control=production_path(ROOT, 'install')/'gz_ros2_control/lib'
                    capture=production_path(ROOT, 'install')/'joint_command_capture/lib'
                    renderer=production_path(ROOT, 'install')/'ignition_rendering_vendor/opt/ignition-rendering6/lib'
                    sensor=production_path(ROOT, 'install')/'ignition_sensors_vendor/lib/libignition-sensors6-gpu_lidar.so'
                    expected={str(path):hashlib.sha256(path.read_bytes()).hexdigest()
                              for path in [control/'libign_ros2_control-system.so',
                                  control/'libgz_ros2_control-system.so',
                                  control/'libgz_hardware_plugins.so',
                                  capture/'libjoint_command_capture_core.so',
                                  (renderer/'libignition-rendering6.so').resolve(),
                                  (renderer/'ign-rendering-6/engine-plugins/libignition-rendering6-ogre.so').resolve(),
                                  sensor.resolve()]}
                    health_deadline=min(startup_deadline,time.monotonic()+10.)
                    while metrics.poll() is None and time.monotonic()<health_deadline:
                        try:health=json.loads((folder/'metrics/health.json').read_text())
                        except (OSError,ValueError):health={}
                        if runtime_metrics_ready(health,expected):break
                        time.sleep(.1)
                    else:raise RuntimeError('RUNTIME_METRICS_CAPTURE_HEALTH_REFUSED')
                    manifest['metrics_capture_health']=health
                    write()
                    # Reference capture precedes cargo spawn/execution. It does
                    # not authorize a job without explicit --start.
                    if args.capture_physics:
                        physics_command=['/usr/bin/python3',str(ROOT/'scripts/production/physics_reference.py'),
                            '--run-dir',str(folder/'runtime'),'--output',str(folder/'reference'),
                            '--contact-topic',env['ELFIN_BOX_CONTACT_TOPIC'],
                            '--duration-s',str(client_timeout_s(start=args.start,three_box=args.three_box,
                                prepick_replans=args.prepick_replans,recovery_receipt=manifest.get('pickup_recovery_config'),
                                box_count=args.box_count,driver_timeout_s=args.driver_timeout_s,
                                entry_survey_receipt=manifest.get('entry_survey_config'),**operation_budgets)+60.)]
                        manifest['physics_command']=physics_command
                        write()
                        with (folder/'physics.log').open('w') as physics_log:
                            physics=subprocess.Popen(physics_command,env=env,stdout=physics_log,
                                stderr=subprocess.STDOUT,start_new_session=True)
                        # First actual pose is available before a scored unit.
                        # Contacts may legitimately begin only after box spawn.
                        deadline=time.monotonic()+10.
                        reference_health={}
                        while physics.poll() is None and time.monotonic()<deadline:
                            try:reference_health=json.loads((folder/'reference/health.json').read_text())
                            except (OSError,ValueError):reference_health={}
                            if reference_health.get('error'):break
                            if reference_health.get('pose_samples',0)>0 and not reference_health.get('finished'):break
                            time.sleep(.1)
                        if (physics.poll() is not None or reference_health.get('error')
                                or not reference_health.get('pose_samples',0)):
                            raise RuntimeError('REFERENCE_CAPTURE_HEALTH_REFUSED')
                        manifest['reference_capture_health']=reference_health;write()
                    return run_client('driver',True) if args.start else 0
                def record_startup_admission(admission):
                    (folder/'startup_admission.json').write_text(json.dumps(admission,indent=2)+'\n')
                    manifest['startup_admission']=admission;write()
                if result==0:
                    from luggage_gazebo.startup_admission import run_after_controller_probe
                    result,_=run_after_controller_probe(folder/'startup/controller_manager',launch,
                        deadline=startup_deadline,on_ready=run_ready_work,
                        on_admission=record_startup_admission)
                manifest['launch_exit_code']=launch.poll()
                # Flush the bounded pre-trigger cache before stopping sensors.
                snapshot=flush_sensor_snapshot(probe)
                (folder/'snapshot.json').write_text(json.dumps(snapshot,indent=2)+'\n')
                manifest['snapshot_exit_code']=0 if snapshot['success'] else 1
                if not snapshot['success']:manifest['missing'].append(snapshot['reason'])
                stop(bag)
                bag=None
                metadata=folder/'sensor_window/metadata.yaml'
                manifest['capture_complete']=metadata.is_file() and snapshot['success']
                if metadata.is_file():
                    import yaml
                    bag_info=yaml.safe_load(metadata.read_text())['rosbag2_bagfile_information']
                    manifest['sensor_message_count']=bag_info['message_count']
                    manifest['sensor_topics']={row['topic_metadata']['name']:row['message_count']
                        for row in bag_info['topics_with_message_count']}
                    if launch.poll() is not None and not bag_info['message_count']:
                        manifest['sensor_capture']='not_applicable_before_sensor_start'
                    elif not bag_info['message_count']:
                        manifest['capture_complete']=False
                if not manifest['capture_complete']:manifest['missing'].append('nonempty bounded sensor bag')
                write()
    except Exception as error:
        result=1
        manifest['exception']=type(error).__name__+':'+str(error)
        write()
        if bag is not None and bag.poll() is None:
            try:
                manifest['exception_snapshot']=flush_sensor_snapshot(probe)
            except Exception as capture_error:
                manifest['exception_snapshot']=dict(success=False,reason=str(capture_error))
            write()
    finally:
        stop(client)
        stop(bag)
        # Recorder owns its native queries: finish a current<=3s read before
        # terminating its stream. Group SIGINT could corrupt that final read.
        stop(physics,signal_group=False)
        if physics is not None:
            manifest['physics_exit_code']=physics.returncode
            write()
            finish_reference_capture(folder,manifest,physics.returncode)
        if args.capture_suction_inputs:
            try:
                manifest['suction_input_capture']['audit'] = audit_selected_inputs(folder)
                if not manifest['suction_input_capture']['audit']['complete']:
                    manifest['capture_complete'] = False
                    manifest['missing'].append('exact selected suction inputs')
            except Exception as error:
                manifest['suction_input_capture']['audit_error'] = type(error).__name__+':'+str(error)
                manifest['capture_complete'] = False
                manifest['missing'].append('selected suction input audit')
        finish_owned_launch(launch, pidfile, folder, manifest)
        stop(metrics)
        if metrics_log is not None:metrics_log.close()
        for name in ('launch.log', 'metrics.log', 'bag.log', 'physics.log', 'readiness.log', 'driver.log'):
            drop_empty_log(folder / name)
        if metrics is not None:
            try:
                manifest['runtime_metrics']=json.loads((folder/'metrics/summary.json').read_text())
                if metrics.returncode!=0 or not manifest['runtime_metrics']['capture_complete']:
                    raise ValueError('RUNTIME_METRICS_INCOMPLETE')
            except (OSError,ValueError,KeyError) as error:
                manifest['capture_complete']=False
                manifest['missing'].append('runtime metrics: '+str(error))
        if args.start:finish_failure_window(folder,manifest)
        if args.start and manifest.get('observation_sources_resolved') in ('lidar','rgbd_lidar'):
            finish_lidar_evidence(folder,manifest,consumer='entry-survey' if args.entry_survey_only else 'prepare',
                allow_priors=bool(survey_input) or args.map_initialization=='verified-empty')
        if manifest['missing']:manifest['capture_complete']=False
        manifest['residuals_after']=residuals()
        manifest['replay_possible']=manifest['capture_complete']
        manifest['outcome'],result=final_result(manifest,result,start=args.start,three_box=args.three_box,
            box_count=args.box_count,entry_survey_only=args.entry_survey_only,declared_size=args.eval_declared_size,
            driver=json.loads((folder/'driver/manifest.json').read_text()) if (folder/'driver/manifest.json').is_file() else None)
        manifest['finished_at']=datetime.now().astimezone().isoformat()
        manifest['finished_monotonic_ns']=time.monotonic_ns()
        write()
        probe.destroy_node();rclpy.shutdown()
    print(json.dumps({key:manifest[key] for key in ('outcome','capture_complete','residuals_after')}))
    return result or (1 if manifest['residuals_after'] else 0)


if __name__=='__main__':
    raise SystemExit(main())
