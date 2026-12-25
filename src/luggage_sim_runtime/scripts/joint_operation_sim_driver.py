#!/usr/bin/env python3
"""Explicitly authorized, observed full-operation simulation diagnostic client.

Spawn responses are physics-only and never supply detection/model/map inputs.
Planning consumes exclusively the detector and selected map owner. Every RPC/action boundary
is serialized with its ROS type so a refusal remains inspectable.
"""
import argparse
import os
import signal
import hashlib
from itertools import count
import json
import copy
import math
from pathlib import Path
import sys
import threading
import time
from luggage_sim_runtime import DEFAULT_MAP_INITIALIZATION, SIM_ENGINE
from luggage_sim_runtime.driver_command import require_saturation_hold
from luggage_sim_runtime.operation_workload import (
    failure_classification, require_capacity_resource_headroom, workload_count)
from luggage_sim_runtime.operation_initialization import (
    ObservedStartup, begin_initialization, finish_initialization)
from luggage_sim_runtime.startup_observation import (
    APERTURE_GOAL_TOLERANCE_RAD, SITE_GOAL_TOLERANCE_RAD,
    initial_view_names, site_view, unknown_interior_scene, APERTURE_VIEW, aperture_joint_values)
from luggage_sim_runtime.sensor_window_progress import (
    FAILURE_HOLD_SECONDS, FAILURE_SENSOR_TOPICS, POST_SECONDS, RELEASED_STAGE,
    SensorWindowProgress, wait_for_window)

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rclpy.serialization import serialize_message
from sensor_msgs.msg import JointState, Image, CameraInfo, PointCloud2
from std_msgs.msg import String
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.msg import Constraints, JointConstraint
from moveit_msgs.srv import GetPlanningScene, ApplyPlanningScene, GetPositionIK
from moveit_msgs.msg import PlanningScene, CollisionObject
from luggage_msgs.action import ExecuteJointOperationV2
from luggage_msgs.msg import SuctionTopDomainV2, DetectionFrame
from luggage_msgs.srv import DetectLuggage, PrepareJointOperationV2
from luggage_sim_runtime.pickup_protocol import JOINT_PROTOCOLS
from uld_occ_observer.msg import UpdateReceipt
from luggage_mapping.session import OperationMapSession
from luggage_planning.joint_operation.map_inputs import operation_map_port
from luggage_planning.joint_operation.runtime_ports import OperationRpc
from luggage_planning.placement_prior.contracts import Transform
from controller_manager_msgs.srv import ListControllers
import yaml
from luggage_sim_runtime.operation_readiness import wait_active_controllers, wait_static_scene
from luggage_planning.joint_operation.atlas_activation import require_atlas_disabled
from luggage_perception.declared_size import INPUT_SOURCE, TOPIC
from luggage_sim_runtime.operation_pickup import ObservedPickupPreparation
from luggage_sim_runtime.operation_motion import execute_observation_goal
from luggage_sim_runtime.observer_failure_capture import ObserverFailureCapture
from luggage_description.scene_tf_config_utils import load_scene_tf_config, world_transform
from scipy.spatial.transform import Rotation


JOINTS = ['elfin_joint%d'%i for i in range(1,7)]
RECORD_BYTES_PER_BOX = 256 * 1024**2


from luggage_sim_runtime.operation_cycle import can_reprepare_before_pick, confirmed_return, run_observed_cycle, transition
from luggage_planning.joint_operation import cycle
from luggage_sim_runtime.acquisition_capture import AcquisitionCapture, SELECTED_INPUT_TOPICS


class DriverInterrupted(KeyboardInterrupt):
    """Bypass recoverable operation errors and retain the signal time across cancellation."""
    def __init__(self, signum):
        self.monotonic_s = time.monotonic()
        super().__init__(signal.Signals(signum).name)


def interrupt_driver(signum, frame):
    # A subsequent SIGTERM is the supervisor's hard escalation.
    signal.signal(signal.SIGTERM, signal.SIG_DFL)
    raise DriverInterrupted(signum)


def load_diagnostic_views(path, launch):
    """Explicit offline-generated observation goals, bound to this exact cell.

    These are MoveGroup goals, never trajectory/collision approval or map data.
    Each executed view still needs actual settled sensor evidence.
    """
    if not path:return {}
    record=json.loads(Path(path).read_text())
    if (record.get('schema')!='diagnostic_observation_poses_v1'
            or record.get('model_sha256')!=launch['model_sha256']
            or record.get('scene_revision')!=launch['scene_revision']):
        raise ValueError('OBSERVATION_VIEW_IDENTITY_MISMATCH')
    poses=record.get('poses')
    if not isinstance(poses,dict) or not poses:
        raise ValueError('OBSERVATION_VIEWS_REQUIRED')
    for name,pose in poses.items():
        values=pose.get('values',[])
        if (not name or pose.get('valid') is not True or len(values)!=6
                or any(type(value) not in (float,int) or not math.isfinite(value) for value in values)):
            raise ValueError('OBSERVATION_VIEW_JOINTS_INVALID')
    return poses


class DeclaredSizeWitness:
    """Latches the spawner's ground truth to witness the perception declared-size fixture."""
    def __init__(self, node):
        self.payload = None
        self.count = 0
        self.received_at = None
        node.create_subscription(String, TOPIC, self._on_ground_truth,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def _on_ground_truth(self, message):
        self.payload = json.loads(message.data)
        self.count += 1
        self.received_at = time.monotonic()


def _freeze_observer(driver):
    clock = getattr(driver, '_capture_clock', None)
    if clock is not None and workload_count(driver.args) is None:
        stamp = clock.clock.sec * 10**9 + clock.clock.nanosec
        kind = Clock.__module__ + '.' + Clock.__name__
        driver.failure_capture.trigger(source_clock=(stamp, kind, serialize_message(clock)))
    else:
        driver.failure_capture.trigger()


class _RefusalProgress:
    """Keep the same wait and deadline, including the tick in flight at receipt."""

    def __init__(self, progress):
        self.progress = progress

    def coverage(self, start_ns, end_ns):
        result = self.progress.coverage(start_ns, end_ns)
        if result['complete']:
            result['complete'] = all(row['last_ns'] > end_ns for row in result['topics'].values())
        return result


class OperationSimDriver(Node):
    def __init__(self, args):
        self.pickup_protocol = JOINT_PROTOCOLS[args.sim_engine]
        super().__init__('joint_operation_sim_driver', parameter_overrides=[])
        self.set_parameters([rclpy.parameter.Parameter('use_sim_time',value=True)])
        self.args = args
        self.cycle_state = cycle.CycleState(cycle.Phase.READY, '', 0)
        self.prepare_epoch = ''
        self.folder = Path(args.evidence)
        self.folder.mkdir(parents=True, exist_ok=False)
        self.launch = json.loads(Path(args.run_dir,'launch.json').read_text())
        if self.launch.get('engine', SIM_ENGINE) != args.sim_engine:
            raise ValueError('SIMULATION_ENGINE_MISMATCH')
        self.map_backend = self.launch['map_owner']['backend']
        map_receipt_type, map_receipt_topic = ((UpdateReceipt, '/uld_occ_observer/receipts')
            if self.map_backend == 'observer' else (String, '/cargo_map/physical_input_status'))
        self.extra_views=load_diagnostic_views(args.view_poses,self.launch)
        self.records, self.stages, self.joint, self.domain = [], [], None, None
        self._record_bytes=0
        box_count = workload_count(args)
        self.record_limit_bytes = RECORD_BYTES_PER_BOX * (1 if box_count is None else box_count)
        self._record_lock=threading.RLock()
        self.images = {}
        self.sensor_diagnostics = {}
        self.clock_count = 0
        self.last_clock_ns = -1
        self.sensor_window_progress = SensorWindowProgress()
        self.failure_capture = None
        self._operation_capture = None
        self._capture_lock = threading.Lock()
        self._sensor_callback_groups = []
        self._static_tf_blocks={}
        self._capture_number=1
        self.completed_boxes=[]
        # Every authorized observed cycle needs its selected raw acquisition.
        # Single-box and multi-box modes share the same preparation lifecycle.
        self.truth_pickup = os.environ.get('ELFIN_SIM_PICKUP_TRUTH') == '1'
        self.pickup_capture=AcquisitionCapture() if getattr(args,'start',False) and not self.truth_pickup else None
        self.pickup_capture_active=self.pickup_capture is not None
        self.pickup_capture_count=0
        self.pickup_capture_required=SELECTED_INPUT_TOPICS
        if self.pickup_capture is not None:
            inputs=[(name,Image) for name in self.pickup_capture_required[:2]]
            inputs.extend([(self.pickup_capture_required[2],CameraInfo),
                (self.pickup_capture_required[3],Image),(self.pickup_capture_required[4],Image),
                (self.pickup_capture_required[5],PointCloud2),
                ('/luggage/preprocessed/camera/color/camera_info',CameraInfo),
                ('/luggage/perception/detection_frame',DetectionFrame)])
            self.subscribe_pickup_inputs(inputs)
        if getattr(args, 'failure_hold_s', 0.) > 0:
            self.failure_capture = ObserverFailureCapture(self.folder/'observer_failure',
                memory_limit=512*1024*1024,
                disk_limit=(768 if getattr(args,'capture_operation',False) else (256 if box_count == 1 else 384))*1024*1024)
            for topic,cls in [('/joint_states',JointState),('/tf',TFMessage),
                    ('/tf_static',TFMessage),(map_receipt_topic,map_receipt_type),
                    ('/luggage/observation/optical_points',PointCloud2),
                    ('/luggage/observation/lidar_points',PointCloud2),
                    ('/luggage/observation/optical_points_unmasked',PointCloud2),
                    ('/luggage/observation/self_mask_status',String),
                    ('/camera/color/image_raw',Image),('/camera/depth/image_raw',Image),
                    ('/camera/depth/camera_info',CameraInfo)]:
                reliable_images = topic in ('/camera/color/image_raw', '/camera/depth/image_raw')
                qos = (QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
                       if topic=='/tf_static' else QoSProfile(depth=5) if reliable_images
                       else qos_profile_sensor_data)
                # One group per stream: serialization on a large cloud must not
                # exclude /clock or another topic's lightweight progress update.
                group = MutuallyExclusiveCallbackGroup()
                self._sensor_callback_groups.append(group)
                self.create_subscription(cls,topic,lambda msg,t=topic,c=cls:self.capture_sensor(t,c,msg),
                    qos,callback_group=group)
        self.create_subscription(JointState,'/joint_states',lambda msg:setattr(self,'joint',msg),qos_profile_sensor_data)
        self.create_subscription(SuctionTopDomainV2,'/luggage/suction_top_domain_v2',
            lambda msg:setattr(self,'domain',msg),qos_profile_sensor_data)
        self._clock_callback_group = MutuallyExclusiveCallbackGroup()
        self.create_subscription(Clock,'/clock',self.capture_clock,qos_profile_sensor_data,
            callback_group=self._clock_callback_group)
        for key, cls, topic in [('rgb',Image,'/luggage/preprocessed/camera/color/image'),
                ('depth',Image,'/luggage/preprocessed/camera/depth/image'),
                ('info',CameraInfo,'/camera/depth/camera_info' if self.truth_pickup else '/luggage/preprocessed/camera/depth/camera_info')]:
            self.create_subscription(cls,topic,lambda msg,k=key:self.images.__setitem__(k,msg),qos_profile_sensor_data)
        for key,cls,topic in [
                ('depth_status',String,'/luggage/observation/status'),
                ('lidar_status',String,'/luggage/observation/lidar_status'),
                ('self_mask_status',String,'/luggage/observation/self_mask_status'),
                ('map_receipt',map_receipt_type,map_receipt_topic),
                ('lidar',PointCloud2,'/livox/lidar'),
                ('optical_rays',PointCloud2,'/luggage/observation/optical_points')]:
            self.create_subscription(cls,topic,
                lambda msg,k=key:self.sensor_diagnostics.__setitem__(k,msg),qos_profile_sensor_data)
        self.create_subscription(DetectionFrame,'/luggage/perception/detection_frame',
            lambda msg:self.sensor_diagnostics.__setitem__('detection_frame',msg),qos_profile_sensor_data)
        self.create_subscription(String,'/luggage/simulation_release',
            lambda msg:self.record('physics_release_report',msg),QoSProfile(
                depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        from luggage_msgs.action import RecoverOrSkipBoxV1
        self.skip_box=ActionClient(self,RecoverOrSkipBoxV1,'/joint_operation/recover_or_skip_box')
        self.prepare = self.create_client(PrepareJointOperationV2,'/joint_operation/prepare')
        self.detect = self.create_client(DetectLuggage,'/luggage_detector/detect_luggage')
        self.spawn = self.pickup_protocol.connect(self, "spawn")
        self.finalize = self.pickup_protocol.connect(self, "finalize")
        self.execute = ActionClient(self,ExecuteJointOperationV2,'/joint_operation/execute')
        self.move = ActionClient(self,MoveGroup,'/move_action')
        self.view_ik = self.create_client(GetPositionIK,'/compute_ik')
        self.controllers = self.create_client(ListControllers,'/controller_manager/list_controllers')
        self.scene = self.create_client(GetPlanningScene,'/get_planning_scene')
        self.apply_scene = self.create_client(ApplyPlanningScene,'/apply_planning_scene')
        from luggage_sim_runtime.operation_driver_map import driver_map_parameters
        self.map_rpc=OperationRpc(self.record)
        map_parameters=driver_map_parameters(self.launch)
        self.map_port=operation_map_port(self, backend=self.map_backend,
            scene_config=load_scene_tf_config(self.launch['resolved']['scene_tf_config']),
            param=lambda name,default:map_parameters.get(name,default),
            call=self.map_rpc.call,recorder=self.record)
        self.map_session=OperationMapSession(self,backend=self.map_backend,snapshot_port=self.map_port,
            scene_revision=self.launch['scene_revision'],call=self.map_rpc.call)
        self.pickup_task_id = ''
        self.pickup_preparation = ObservedPickupPreparation(self, getattr(args,'pickup_recovery_config',None))
        self.declared_size = None
        if getattr(args,'eval_declared_size',False):
            self.declared_size = DeclaredSizeWitness(self)
            self.pickup_preparation.declared_size = self.declared_size

    def capture_sensor(self,topic,cls,message):
        stamp = (message.transforms[0].header.stamp if topic=='/tf' and message.transforms
                 else message.header.stamp if hasattr(message,'header') else None)
        stamp_ns = stamp.sec*10**9+stamp.nanosec if stamp is not None else None
        raw=serialize_message(message);kind=cls.__module__+'.'+cls.__name__
        key=tuple(sorted(v.child_frame_id for v in message.transforms)) if topic=='/tf_static' else False
        if key:self._static_tf_blocks[key]=(topic,kind,raw)
        capture_stamp_ns = stamp_ns if stamp_ns is not None else (self.sensor_window_progress.boundary_ns() or 0)
        with self._capture_lock:
            admitted = self.failure_capture.add(topic, kind, raw, persistent=key, stamp_ns=capture_stamp_ns)
            if self._operation_capture is not None:
                self._operation_capture.add(topic,kind,raw,persistent=key,stamp_ns=capture_stamp_ns)
        if admitted:
            self.sensor_window_progress.add(topic, stamp_ns)
        if self.pickup_capture_active and topic in ('/tf','/joint_states'):
            stamp=(message.transforms[0].header.stamp if topic=='/tf' and message.transforms
                   else message.header.stamp if hasattr(message,'header') else None)
            if stamp is not None:self.pickup_capture.add(topic,kind,
                stamp.sec*10**9+stamp.nanosec,raw)

    def capture_clock(self, message):
        stamp = message.clock.sec*10**9 + message.clock.nanosec
        self._capture_clock = message
        if stamp > self.last_clock_ns:
            self.clock_count += 1
            self.last_clock_ns = stamp
        self.sensor_window_progress.clock(stamp)

    def hold_failure_capture(self):
        capture = getattr(self, 'failure_capture', None)
        start_ns = getattr(capture, 'trigger_source_ns', None)
        if start_ns is None:
            start_ns = self.sensor_window_progress.boundary_ns()
        if start_ns is None:
            result = dict(complete=False, reason='FAILURE_CAPTURE_CLOCK_MISSING')
        else:
            progress = self.sensor_window_progress
            if getattr(self, '_prepare_received', None) is not None:
                progress = _RefusalProgress(progress)
            result = wait_for_window(progress, start_ns, POST_SECONDS, self.args.failure_hold_s)
            if getattr(capture, 'trigger_clock_ns', None) is not None:
                result['trigger_clock_ns'] = capture.trigger_clock_ns
        self.record('failure_capture_wait.json',json.dumps(result).encode())
        return result

    def subscribe_pickup_inputs(self, inputs, *, reliable_color=True):
        from luggage_sim_runtime.acquisition_capture import RGB_TOPIC
        # Exact-input recording must not wait behind domain/service callbacks.
        # MuJoCo mirrors RGB reliably so the selected exposure survives DDS fragmentation.
        for topic, cls in inputs:
            group = MutuallyExclusiveCallbackGroup()
            self._sensor_callback_groups.append(group)
            reliable = reliable_color and topic == RGB_TOPIC
            self.create_subscription(cls, topic,
                lambda msg, t=topic, c=cls: self.capture_pickup_input(t, c, msg),
                QoSProfile(depth=5) if reliable else qos_profile_sensor_data, callback_group=group)

    def capture_pickup_input(self,topic,cls,message):
        stamp=message.header.stamp
        if not self.pickup_capture_active:
            if self.pickup_capture is not None:
                self.pickup_capture.record_late_arrival(topic, stamp.sec*10**9+stamp.nanosec)
            return
        self.pickup_capture.add(topic,cls.__module__+'.'+cls.__name__,
            stamp.sec*10**9+stamp.nanosec,serialize_message(message))

    def trigger_operation_capture(self):
        """Keep the earlier operation artifact and reserve the terminal window."""
        with self._capture_lock:
            if self.failure_capture is None or self._operation_capture is not None:return
            earlier = self.failure_capture
            self.failure_capture = earlier.fork_window(earlier.folder.with_name(earlier.folder.name+'_terminal'))
            self._operation_capture = earlier
            # Automatic post-place evidence is a bounded stage window. Keeping
            # it open through every view and the return motion exhausts a fixed
            # disk cap. Explicit --capture-operation remains a separate stream.
            earlier.trigger(post_window_s=(None if getattr(self.args,'capture_operation',False)
                                          else earlier.window_s))

    def require_release_capture(self, *, started=None):
        if self._operation_capture is None:
            raise RuntimeError('RELEASE_CAPTURE_MISSING')
        return self._operation_capture.wait_for_post_brackets(
            FAILURE_SENSOR_TOPICS, self.args.failure_hold_s, started=started)

    def close_captures(self):
        errors = []
        for capture in (self.failure_capture, getattr(self,'_operation_capture',None)):
            if capture is None:continue
            try:capture.close()
            except Exception as error:
                errors.append('observer_close_error:'+type(error).__name__+':'+str(error))
            if getattr(capture,'dropped',0):errors.append('observer_window_dropped_records')
        return errors

    def rotate_capture(self):
        self.pickup_capture_active=self.pickup_capture is not None
        if self.failure_capture is None:return
        if self.close_captures():raise RuntimeError('OBSERVER_WINDOW_DROPPED_RECORDS')
        self._operation_capture=None
        self._capture_number+=1
        self.failure_capture=ObserverFailureCapture(self.folder/('observer_box'+str(self._capture_number)),
            memory_limit=512*1024*1024,disk_limit=384*1024*1024)
        for key,(topic,kind,raw) in tuple(self._static_tf_blocks.items()):
            self.failure_capture.add(topic,kind,raw,persistent=key)

    def require_capture_closure(self):
        if self.close_captures():raise RuntimeError('OBSERVER_WINDOW_DROPPED_RECORDS')

    def record(self, name, message):
        with self._record_lock:return self._record_locked(name,message)

    def bind_cycle_records(self, kind, *files):
        """Index this cycle's CDR evidence files into the live cycle entry."""
        cycles = getattr(self,'cycles',None)
        if not cycles:return
        cycles[-1].setdefault(kind,[]).extend(files)

    def _record_locked(self, name, message):
        raw = message if isinstance(message,bytes) else serialize_message(message)
        if self._record_bytes+len(raw)>self.record_limit_bytes:
            raise RuntimeError('DRIVER_CAPTURE_LIMIT')
        file = '%04d_%s.cdr'%(len(self.records),name)
        if name.startswith('physics_'):
            (self.folder/'reference').mkdir(exist_ok=True)
            file = 'reference/'+file
        (self.folder/file).write_bytes(raw)
        self._record_bytes+=len(raw)
        self.records.append(dict(file=file,ros_type='raw_bytes' if isinstance(message,bytes) else type(message).__module__+'.'+type(message).__name__,
            bytes=len(raw),sha256=hashlib.sha256(raw).hexdigest(),wall_monotonic=time.monotonic()))
        if name == 'prepare_response' and getattr(self, '_prepare_received', None) is not None:
            self.records[-1]['received_monotonic_s'] = self._prepare_received
        self.flush()
        return file

    def flush(self, **result):
        with self._record_lock:
            # A late lease-release callback may append evidence after the
            # terminal result. Keep that result when refreshing the index.
            self._final_status={**getattr(self,'_final_status',{}),**result}
            if workload_count(getattr(self, 'args', None)) is None:
                self._final_status['until_saturation'] = True
            pending = self.folder/'manifest.pending'
            pending.write_text(json.dumps(dict(records=self.records,
                stages=self.stages,completed_boxes=self.completed_boxes,
                cycles=getattr(self,'cycles',[]),
                size_source='simulation_truth' if getattr(self,'truth_pickup',False) else
                    INPUT_SOURCE if getattr(self,'declared_size',None) is not None else 'measured',
                diagnostic_skip_control=getattr(self.args,'safe_skip_control',None) if hasattr(self,'args') else None,
                arrival_ledger=self.box_ledger.report() if hasattr(self,'box_ledger') else None, **self._final_status),indent=2)+'\n')
            pending.replace(self.folder/'manifest.json')

    def wait(self, predicate, timeout, reason):
        deadline = time.monotonic()+timeout
        while time.monotonic()<deadline and rclpy.ok():
            if predicate():return
            time.sleep(.05)
        raise TimeoutError(reason)

    def future(self, value, timeout, reason):
        done = threading.Event()
        value.add_done_callback(lambda _:done.set())
        if not done.wait(timeout):raise TimeoutError(reason)
        return value.result()

    def call(self, client, request, name, timeout=10., *, deadline=None):
        ready = 10. if deadline is None else min(10.,max(0.,deadline-time.monotonic()))
        if not ready or not client.wait_for_service(timeout_sec=ready):raise TimeoutError(name+'_UNAVAILABLE')
        request_file = self.record(name+'_request',request)
        wait = timeout if deadline is None else min(timeout,max(0.,deadline-time.monotonic()))
        if wait <= 0:raise TimeoutError(name+'_TIMEOUT')
        result = self.future(client.call_async(request),wait,name+'_TIMEOUT')
        if (isinstance(request, PrepareJointOperationV2.Request) and not result.success
                and result.reason.startswith('CPP_DECISION_REFUSED:')
                and getattr(self, '_capture_clock', None) is not None and workload_count(self.args) is None):
            try:
                _freeze_observer(self)
                self._prepare_received = self.failure_capture.trigger_time
            except Exception as error:
                self._capture_trigger_error = str(error)
        response_file = self.record(name+'_response',result)
        if isinstance(request, PrepareJointOperationV2.Request):
            # The wire plan has a revision but no epoch. Retain the pinned
            # request's epoch, including across pickup-view continuation.
            self.prepare_epoch = request.expected_map_epoch
            self.bind_cycle_records('prepare_records',request_file,response_file)
        if deadline is not None and time.monotonic()>=deadline:raise TimeoutError(name+'_TIMEOUT')
        return result

    def action(self, client, goal, name, timeout, *, deadline=None):
        ready = 10. if deadline is None else min(10.,max(0.,deadline-time.monotonic()))
        if not ready or not client.wait_for_server(timeout_sec=ready):raise TimeoutError(name+'_UNAVAILABLE')
        goal_file = self.record(name+'_goal',goal)
        options={}
        skip_control=None
        if name.startswith('execute') and getattr(self.args,'safe_skip_control',None) in ('held-return','held-binding-refusal'):
            from luggage_sim_runtime.skip_diagnostic import LoadedBoundaryCancellation
            skip_control=LoadedBoundaryCancellation(self.record)
        if name.startswith('execute'):
            count = workload_count(self.args)
            def feedback(message):
                stage=message.feedback.stage
                if skip_control is not None:skip_control.feedback(message)
                if count is None:
                    capture = stage == RELEASED_STAGE
                else:
                    capture = getattr(self.args,'capture_operation',False) or (
                        count != 1 and stage.startswith('post_place_explore:'))
                if capture:
                    self.trigger_operation_capture()
            options['feedback_callback']=feedback
        admission = 10. if deadline is None else min(10.,max(0.,deadline-time.monotonic()))
        if admission<=0:raise TimeoutError(name+'_ADMISSION_TIMEOUT')
        handle = self.future(client.send_goal_async(goal,**options),admission,name+'_ADMISSION_TIMEOUT')
        if not handle.accepted:raise RuntimeError(name+'_REJECTED')
        if skip_control is not None:skip_control.accepted(handle)
        try:
            wait = timeout if deadline is None else min(timeout,max(0.,deadline-time.monotonic()))
            if wait<=0:raise TimeoutError(name+'_RESULT_TIMEOUT')
            wrapped = self.future(handle.get_result_async(),wait,name+'_RESULT_TIMEOUT')
        except (TimeoutError, KeyboardInterrupt) as error:
            try:
                self.future(handle.cancel_goal_async(),5.,name+'_CANCEL_TIMEOUT')
                terminal = self.future(handle.get_result_async(),5.,name+'_CANCEL_TERMINAL_TIMEOUT')
                self.record(name+'_cancel_terminal',terminal)
            except Exception as cancel_error:
                if isinstance(error, KeyboardInterrupt):
                    # A cancellation fault must not turn a stop into a safe-skip attempt.
                    raise error from cancel_error
                raise
            raise
        result_file = self.record(name+'_result',wrapped)
        if name.startswith('execute'):
            self.bind_cycle_records('execute_records',goal_file,result_file)
        return wrapped

    def execute_prepared(self,plan,detection,domain,name):
        from luggage_sim_runtime.operation_skip import execution_budget
        budget=execution_budget(self)
        durations=[leg.trajectory.trajectory.points[-1].time_from_start for leg in plan.legs]
        minimum=sum(t.sec+t.nanosec/1e9 for t in durations)
        if not durations or not math.isfinite(budget) or budget<=minimum:
            raise ValueError('TRAJECTORY_TIME_EXCEEDS_OPERATION_BUDGET')
        self.record(name+'_budget',json.dumps(dict(trajectory_time_s=minimum,
            action_budget_s=budget,includes_certification_and_observation=True)).encode())
        if self.uld_guard is not None:
            for leg in plan.legs:
                if not self.uld_guard.check(leg.trajectory.trajectory, leg.name, self.record):
                    raise RuntimeError('ULD_PATH_COLLISION:'+leg.name)
        return self.action(self.execute,ExecuteJointOperationV2.Goal(plan=plan,
            detection=detection,top_domain=domain,budget_s=budget),name,budget+10.,deadline=self.operation_execution_deadline)

    def capture_failure_state(self):
        """Latest failed boundary; preserve capture errors without masking cause."""
        failures=[]
        for name,read in (
                ('planning_scene',lambda:self.read_scene('failure_current_scene')),
                ('map',lambda:self.map_port.capture_diagnostics(
                    expected_epoch=self.map_session.validity(stage='failure_validity').epoch,
                    deadline=time.monotonic()+15.))):
            try:
                receipt=read()
                if name=='map':
                    self.record('failure_map_receipt',json.dumps(receipt).encode())
            except Exception as error:
                failures.append(name)
                self.record('failure_'+name+'_capture_error',json.dumps(dict(
                    error=type(error).__name__+':'+str(error))).encode())
        return failures

    def stage(self, name, function, *, result_failure=None):
        began = time.monotonic()
        row = dict(stage=name,begin=began,outcome='running')
        self.stages.append(row)
        interrupted = None
        try:
            self.flush()
            value = function()
            # Semantic refusal must be journaled at the action boundary, but
            # returned to the cycle owner so safe pre-pick recovery can run.
            failure = result_failure(value) if result_failure is not None else None
            row['outcome']='refused' if failure else 'pass'
            if failure:row['reason']=failure
            return value
        except (Exception, KeyboardInterrupt, SystemExit) as error:
            if isinstance(error, DriverInterrupted):
                interrupted = error.monotonic_s
            row.update(outcome='refused',reason=type(error).__name__+':'+str(error))
            raise
        finally:
            row['elapsed_s']=(interrupted if interrupted is not None else time.monotonic())-began
            self.flush()

    def readiness(self):
        from luggage_sim_runtime.controller_probe import require_verified_startup
        controllers = require_verified_startup(self.args.evidence)
        atlas = self.launch.get('operation_atlas',{})
        require_atlas_disabled(atlas.get('mode'))
        self.wait(lambda:self.joint is not None and self.clock_count>1 and ('info' in self.images if getattr(self,'truth_pickup',False) else len(self.images)==3),
                  120.,'SENSOR_OR_JOINTS_NOT_READY')
        self.wait(lambda:self.count_publishers('/clock')==1,5.,'CLOCK_PUBLISHER_COUNT')
        for client in (self.prepare,self.detect,self.spawn,*self.map_session.ready_clients):
            if not client.wait_for_service(timeout_sec=10.):raise TimeoutError(client.srv_name)
        if not self.execute.wait_for_server(timeout_sec=10.):raise TimeoutError('EXECUTOR_NOT_READY')
        self.wait(lambda:self.count_publishers('/joint_operation/execute/_action/status') == 1,
                  5., 'EXECUTOR_PUBLISHER_COUNT')
        required = {'/placement_prior/check_local_paths','/joint_operation/plan_connection',
                    '/validate_route_v2','/luggage/evaluate_directed_suction_v2',
                    '/luggage/retain_suction_observation_v2','/vacuum/command_v2'}
        self.wait(lambda:required.issubset(dict(self.get_service_names_and_types())),10.,'NATIVE_OR_OBSERVATION_PORT_NOT_READY')
        controllers_deadline = time.monotonic() + 45.
        wait_active_controllers(
            lambda: self.call(self.controllers, ListControllers.Request(), 'ready_controllers',
                              timeout=2., deadline=controllers_deadline),
            deadline=controllers_deadline)
        if not set(JOINTS).issubset(self.joint.name):raise RuntimeError('SIX_JOINTS_MISSING')
        for name,msg in self.images.items():self.record('ready_'+name,msg)
        self.record('ready_joints',self.joint)
        config=load_scene_tf_config(self.launch['resolved']['scene_tf_config'])
        from luggage_planning.motion.static_workspace import required_static_object_ids
        from luggage_planning.joint_operation.scene_admission import StaticWorldAdmission
        xyz,rpy=world_transform(config,'container_link')
        static_world=StaticWorldAdmission(config,Transform(xyz,
            tuple(Rotation.from_euler('xyz',rpy).as_quat())))
        from luggage_planning.motion.static_scene_sync import STATIC_SCENE_READINESS_TIMEOUT_S
        from luggage_planning.motion.moveit_state_validity import DECLARED_STRUCTURE_PAIRS
        static_deadline=time.monotonic()+STATIC_SCENE_READINESS_TIMEOUT_S
        wait_static_scene(lambda:self.read_scene('ready_scene',deadline=static_deadline),
            required_static_object_ids(config),deadline=static_deadline,admit=static_world.admit,
            required_acm_pairs=DECLARED_STRUCTURE_PAIRS if 'robot_pedestal' in required_static_object_ids(config) else ())

        self.uld_guard = None
        if self.args.start:
            from luggage_newton.uld_guard import UldGuard
            self.uld_guard = UldGuard(Path(os.environ['ELFIN_SIM_ASSETS']), xyz, rpy)
            self.view_execution = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')
            self.static_world = static_world
        ready = time.monotonic()
        if ready >= float(os.environ.get('ELFIN_SIM_READY_DEADLINE', 'inf')):
            raise TimeoutError('GRAPH_STARTUP_TIMEOUT')
        receipt = dict(engine=self.args.sim_engine, ready_monotonic_s=ready,
                       pickup_service_suffix=self.pickup_protocol.suffix,
                       controllers=controllers, clock_ns=self.last_clock_ns, clock_updates=self.clock_count,
                       services=sorted(required | {client.srv_name for client in
                           (self.prepare, self.detect, self.spawn, *self.map_session.ready_clients)}),
                       execute='/joint_operation/execute', sensors=sorted(self.images),
                       joints=list(JOINTS), map_backend=self.map_backend, map_source=self.args.map_initialization,
                       scene_revision=self.launch['scene_revision'], model_sha256=self.launch['model_sha256'],
                       calibration_sha256=hashlib.sha256(Path(self.launch['resolved']['scene_tf_config']).read_bytes()).hexdigest())
        pending = self.folder/'readiness.tmp'
        pending.write_text(json.dumps(receipt, indent=2))
        pending.replace(self.folder/'readiness.json')

    def read_scene(self,name, *, deadline=None):
        request=GetPlanningScene.Request()
        request.components.components=1023
        return self.call(self.scene,request,name, **({} if deadline is None else dict(deadline=deadline)))

    def observe_pose(self, name, *, require_uld_observation=True, protect_unknown_interior=False,
                     initialization=None, deadline=None, extra_collision_objects=(), planning_attempts=3,
                     startup=None):
        if name != APERTURE_VIEW:
            target = site_view(self.launch, self.extra_views, name)
        before = self.read_scene('before_observe_'+name, **({} if deadline is None else dict(deadline=deadline)))
        options = {}
        if getattr(self, 'uld_guard', None) is not None:
            self.static_world.admit(before.scene)
            options['admitted_scene'] = before.scene
        if name == APERTURE_VIEW:
            intent_scene = before.scene if before is not None else None
            if extra_collision_objects:
                if intent_scene is None:
                    raise RuntimeError('CONTAINER_VIEW_FULL_SCENE_REQUIRED')
                existing = {obj.id for obj in intent_scene.world.collision_objects}
                if any(obj.id in existing for obj in extra_collision_objects):
                    raise RuntimeError('CONTAINER_VIEW_GUARD_NAMESPACE_ALREADY_OWNED')
                intent_scene = copy.deepcopy(intent_scene)
                intent_scene.world.collision_objects.extend(copy.deepcopy(extra_collision_objects))
            target={'values':aperture_joint_values(self,JOINTS, initialization=initialization,
                scene=intent_scene, **({} if deadline is None else dict(deadline=deadline)))}
        goal = MoveGroup.Goal()
        from luggage_sim_runtime.entry_survey import EntryViewContext
        goal.request.group_name='elfin_arm'
        goal.request.num_planning_attempts = 1 if isinstance(initialization, EntryViewContext) else planning_attempts
        goal.request.allowed_planning_time=10.
        goal.request.max_velocity_scaling_factor=.2;goal.request.max_acceleration_scaling_factor=.1
        goal.request.start_state.is_diff=True
        tolerance = (APERTURE_GOAL_TOLERANCE_RAD if startup is not None and name == APERTURE_VIEW
                     else SITE_GOAL_TOLERANCE_RAD)
        goal.request.goal_constraints=[Constraints(joint_constraints=[
            JointConstraint(joint_name=joint,position=float(value),tolerance_above=tolerance,
                            tolerance_below=tolerance,weight=1.) for joint,value in zip(JOINTS,target['values'])])]
        goal.planning_options.plan_only=False
        if protect_unknown_interior:
            goal.planning_options.planning_scene_diff = unknown_interior_scene(self.launch)
        if extra_collision_objects:
            diff = goal.planning_options.planning_scene_diff
            diff.is_diff = True; diff.robot_state.is_diff = True
            diff.world.collision_objects.extend(copy.deepcopy(extra_collision_objects))
        observe_timeout_s = 300. if os.environ.get('ELFIN_SIM_PICKUP_TRUTH') == '1' else 90.
        if deadline is not None:
            observe_timeout_s = max(0., min(observe_timeout_s, deadline-time.monotonic()))
        execute_observation_goal(self, goal, 'observe_'+name, timeout=observe_timeout_s, **options)
        self.read_scene('after_observe_'+name, **({} if deadline is None else dict(deadline=deadline)))
        if startup is not None:
            joints = startup.qualify(self, name, JOINTS, target['values'], tolerance,
                require_uld=require_uld_observation, deadline=deadline, cancelled=lambda: not rclpy.ok())
        else:
            # Entry survey and later observation jobs own their qualification.
            if deadline is not None and deadline-time.monotonic() < 1.:
                raise TimeoutError('CONTAINER_OBSERVATION_SETTLE_DEADLINE')
            time.sleep(1.)
            validity = self.map_session.validity(stage='view_validity', **({} if deadline is None else dict(deadline=deadline)))
            if require_uld_observation and validity.last_integrated_stamp_ns<=0:
                raise RuntimeError('NO_INTEGRATED_SENSOR_VIEW')
            joints = self.joint
        # Preserve this settled stage even if later motion ages it out of the
        # bounded failure sensor ring. Model bytes + joints retain camera TF.
        for key,msg in self.images.items():self.record('view_'+name+'_'+key,msg)
        self.record('view_'+name+'_joints',joints)

    def return_to_pick_observation(self, plan, *, pickup_present=True):
        """Adapt the shared product return runtime to this diagnostic's ports."""
        from luggage_planning.joint_operation.return_observation import (
            ReturnObservationPorts, return_to_pick_observation)
        xyz,rpy=world_transform(load_scene_tf_config(self.launch['resolved']['scene_tf_config']),'container_link')
        ports=ReturnObservationPorts(
            map_session=self.map_session, map_port=self.map_port,
            read_scene=self.read_scene,
            apply_scene=lambda request,name,**options:self.call(self.apply_scene,request,name,**options),
            observe_pose=self.observe_pose, scene_revision=self.launch['scene_revision'],
            model_sha256=self.launch['model_sha256'],
            world_from_container=Transform(tuple(xyz),tuple(Rotation.from_euler('xyz',rpy).as_quat())),
            collision_policy=self.launch['collision_policy'],
            observe_pose_name=self.launch['resolved']['observe_pose_name'],
            deadline=getattr(self,'operation_execution_deadline',None))
        return return_to_pick_observation(ports,plan,pickup_present=pickup_present)

    def plan(self, *, task_mode=None):
        return self.pickup_preparation.plan(task_mode=task_mode)

    def run(self):
        self.cycles = []
        from luggage_planning.joint_operation.box_ledger import BoxLedger
        from luggage_sim_runtime.operation_skip import SkippedCycle,loaded_receipt,skipped_receipt,record_receipt,fault_receipt
        self.box_ledger=BoxLedger()
        current_cycle = None
        began = time.monotonic()
        try:
            self.stage('readiness',self.readiness)
            if not self.args.start:
                self.flush(outcome='READY_ONLY',capture_complete=True,replay_possible=True)
                return 0
            # Include the first sensor writes after initial-empty declaration;
            # action-only capture cannot explain O changes made during prepare.
            if getattr(self.args,'capture_operation',False):
                self.trigger_operation_capture()
            # --start is an explicit operator authorization for this diagnostic.
            if getattr(self.args, 'entry_survey_config', None):
                from luggage_sim_runtime.operation_entry_survey import initialize_with_entry_survey
                self.stage('entry_survey', lambda: initialize_with_entry_survey(self))
                if getattr(self.args, 'entry_survey_only', False):
                    capture_errors = self.close_captures() if (getattr(self, 'failure_capture', None) is not None
                        or getattr(self, '_operation_capture', None) is not None) else []
                    if capture_errors:
                        raise RuntimeError('ENTRY_SURVEY_CAPTURE_INCOMPLETE')
                    self.flush(outcome='ENTRY_SURVEY_COMPLETE', capture_complete=True, replay_possible=True,
                               product='not_evaluated', stop_classification='entry_survey_only')
                    return 0
            else:
                initialization = self.stage('map_initialization',lambda:begin_initialization(self))
                views=initial_view_names(self.args,self.extra_views)
                policy = self.args.map_initialization
                protected = policy in ('observed-only', 'verified-empty')
                startup = ObservedStartup(initialization) if policy == 'observed-only' else None
                # Resolve every intent before executing the first motion.
                for pose in views:
                    if pose != APERTURE_VIEW:site_view(self.launch,self.extra_views,pose)
                for pose in views:
                    self.stage('observe_'+pose,lambda p=pose:self.observe_pose(p,
                        protect_unknown_interior=protected, initialization=initialization, startup=startup))
                self.stage('return_pick_observe',lambda:self.observe_pose(
                    self.launch['resolved']['observe_pose_name'],require_uld_observation=False,
                    protect_unknown_interior=protected, startup=startup))
                self.stage('qualify_initial_observation',lambda:finish_initialization(
                    self, initialization, startup=startup))
            box_count = workload_count(self.args)
            arrivals = count(1) if box_count is None else range(1, box_count + 1)
            epoch=None
            for index in arrivals:
                require_capacity_resource_headroom(self.args.run_dir,self.record)
                if box_count is None:
                    self.record_limit_bytes = RECORD_BYTES_PER_BOX * index
                if index > 1:
                    self.stage('capture_rotation',self.rotate_capture)
                mode = getattr(self.args, 'first_placement_task', None) if index == 1 else None
                prefix = f'box{index}_' if mode is not None or box_count != 1 else ''
                self.pickup_task_id = None
                self.current_arrival_id = f'arrival-{index:03d}'
                self.current_arrival_index = index
                self.last_skip_result=None
                current_cycle = dict(index=index, prefix=prefix,
                    begin=time.monotonic(), status='running', placed=None)
                self.cycles.append(current_cycle)
                self.flush()
                cycle_result=run_observed_cycle(self,task_mode=mode,prefix=prefix)
                if isinstance(cycle_result,SkippedCycle):
                    receipt=skipped_receipt(self,index,cycle_result.result)
                    transition(self, cycle.ConfirmedSkip(receipt.arrival_id, receipt.removal_receipt))
                    record_receipt(self,current_cycle,receipt)
                    current_cycle.update(status='skipped',placed=False,task_id=self.pickup_task_id,end=time.monotonic())
                    self.flush()
                    self.stage(prefix+'return_pick_ready',lambda:self.return_to_pick_observation(
                        cycle_result.failed_plan,pickup_present=False))
                    confirmed_return(self)
                    transition(self, cycle.Recorded(receipt.arrival_id))
                    current_cycle['end']=time.monotonic();self.flush()
                    continue
                plan,outcome=cycle_result
                self.box_ledger.present(self.current_arrival_id,index)
                source=outcome.final_map_source
                if epoch is None:epoch=source.epoch
                if source.epoch!=epoch:raise RuntimeError('PERSISTENT_MAP_EPOCH_CHANGED')
                current_cycle.update(placed=True, task_id=self.pickup_task_id,
                    request_id=plan.request_id, plan_digest=plan.plan_digest,
                    measured_dimensions=list(plan.predicted_attachment.measured_dimensions_wdh),
                    size_source=INPUT_SOURCE if getattr(self,'declared_size',None) is not None else 'measured',
                    map_epoch=source.epoch, map_revision=source.map_revision)
                capture_errors=self.capture_failure_state() or []
                if capture_errors:raise RuntimeError("CYCLE_BOUNDARY_CAPTURE_INCOMPLETE:"+",".join(capture_errors))
                identity = current_cycle.get("pickup_identity")
                request = self.pickup_protocol.request(self.pickup_protocol.finalize, identity)
                final = self.call(self.finalize, request, 'physics_finalize')
                self.pickup_protocol.verify(final, identity)
                # Complete the same physical cycle even for the final box.
                # A release alone is not readiness to accept the next box.
                self.stage(prefix+'return_pick_ready',lambda:self.return_to_pick_observation(
                    plan,pickup_present=False))
                confirmed_return(self,source)
                if box_count is None:
                    ready = self.stages[-1]
                    current_cycle['release_wait'] = self.require_release_capture(
                        started=ready['begin'] + ready['elapsed_s'])
                # A return-motion failure needs recent prehistory, not a stream
                # already frozen at release. Keep this terminal ring rolling
                # until the full cycle has actually reached next-ready.
                if self.failure_capture is not None:self.failure_capture.trigger()
                record_receipt(self,current_cycle,loaded_receipt(self,index,plan))
                transition(self, cycle.Recorded(self.current_arrival_id))
                current_cycle.update(status='complete', end=time.monotonic())
                self.completed_boxes.append(dict(index=index,task_mode=mode,plan_digest=plan.plan_digest,
                    map_epoch=source.epoch,map_revision=source.map_revision,success=True))
                self.flush()
            if getattr(self,'failure_capture',None) is not None:
                self.stage('capture_close',self.require_capture_closure)
            outcome_name=('THREE_BOX_PASS' if getattr(self.args,'three_box',False)
                          else 'TWO_BOX_PASS' if box_count==2
                          else 'BOX_LIMIT_REACHED' if box_count>1 else 'FULL_CYCLE_PASS')
            if self.box_ledger.report()['skipped']:outcome_name='BOX_SEQUENCE_PROCESSED_WITH_SKIPS'
            self.flush(outcome=outcome_name,capture_complete=True,replay_possible=True,
                       stop_classification='experiment_limit' if box_count>1 else 'requested_cycle_complete')
            return 0
        except (Exception, KeyboardInterrupt, SystemExit) as error:
            reason = type(error).__name__+':'+str(error)
            # Some checks (e.g. spawn response validation) fail between stages.
            # Record that live exception without relabelling a completed RPC.
            stages = getattr(self, 'stages', [])
            if not stages or stages[-1]['outcome'] != 'refused':
                observed = error.monotonic_s if isinstance(error, DriverInterrupted) else time.monotonic()
                stages.append(dict(stage='driver_exception', begin=began, elapsed_s=observed-began,
                                   outcome='refused', reason=reason))
            # Recovery diagnostics can block or fail during supervisor teardown.
            self.flush(outcome='INCOMPLETE',reason=reason,capture_complete=False,replay_possible=False)
            if current_cycle is not None:
                transition(self, cycle.Cancelled(reason))
            if current_cycle is not None and current_cycle['status'] == 'running':
                current_cycle.update(status='failed', end=time.monotonic(),
                    task_id=self.pickup_task_id, reason=reason)
                fault_receipt(self,current_cycle,current_cycle['reason'])
                self.flush()
            elif current_cycle is not None and current_cycle['status']=='skipped':
                current_cycle.update(end=time.monotonic(),next_ready_failure=str(error))
                self.flush()
            # This boundary is terminal: recoverable refusals stay inside the
            # cycle. Preserve the configured post-failure window for every
            # terminal stage, including single-box observation qualification.
            # Error spelling and box count must not decide evidence retention.
            post_capture={'complete':False}
            capture_close_errors=[]
            if getattr(self,'failure_capture',None) is not None:
                try:
                    if hasattr(self, '_capture_trigger_error'):
                        raise RuntimeError(self._capture_trigger_error)
                    if getattr(self, '_prepare_received', None) is None:
                        _freeze_observer(self)
                    post_capture=self.stage('failure_stationary_capture',self.hold_failure_capture)
                except Exception as capture_error:
                    post_capture={'complete':False,'reason':type(capture_error).__name__+':'+str(capture_error)}
                finally:
                    try:capture_close_errors.extend(self.close_captures())
                    except Exception as close_error:
                        post_capture={'complete':False,'reason':type(close_error).__name__+':'+str(close_error)}
            capture_errors=self.capture_failure_state() or []
            capture_errors.extend(capture_close_errors)
            if getattr(self,'failure_capture',None) is not None and not post_capture['complete']:
                capture_errors.append('failure_post_window_incomplete')
            if any(getattr(capture,'dropped',0) for capture in
                    (getattr(self,'failure_capture',None),getattr(self,'_operation_capture',None))):
                capture_errors.append('observer_window_dropped_records')
            for name,msg in self.sensor_diagnostics.items():self.record('failure_'+name,msg)
            if self.domain is not None:self.record('failure_top_domain',self.domain)
            for name,msg in self.images.items():self.record('failure_'+name,msg)
            if self.joint is not None:self.record('failure_joints',self.joint)
            self.flush(outcome='INCOMPLETE',reason=reason,
                       stop_classification=failure_classification(str(error)),
                       capture_complete=not capture_errors,replay_possible=not capture_errors,
                       failure_post_capture=post_capture,
                       latest_boundary_capture_errors=capture_errors)
            print(str(error),flush=True)
            return 1


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sim-engine", choices=tuple(JOINT_PROTOCOLS), default=SIM_ENGINE)
    parser.add_argument('--start',action='store_true',help='Explicitly authorize the simulation workload')
    parser.add_argument('--map-initialization',choices=('declared-empty','observed-only','verified-empty'),
        default=DEFAULT_MAP_INITIALIZATION,help='Observed-only aims through the aperture (or uses explicit views) without declaring free space')
    parser.add_argument('--run-dir',required=True)
    parser.add_argument('--evidence',required=True)
    parser.add_argument('--views',help='Up to three explicit initial views; observed-only defaults to geometry-derived aperture aim')
    parser.add_argument('--entry-survey-config',help='Explicit once-per-empty-ULD survey policy JSON (strict v1 or partial-map v2)')
    parser.add_argument('--entry-survey-only',action='store_true',help='Stop before spawn/Prepare after entry coverage; no product sample')
    parser.add_argument('--view-poses',help='Exact model/scene-bound diagnostic observation goals JSON')
    parser.add_argument('--failure-hold-s',type=float,default=0.,
        help='Diagnostic stationary observer capture after a terminal source refusal (0..60 s)')
    parser.add_argument('--pickup-recovery-config',help='Explicit extra-view limits, camera sampling and association policy JSON; omitted disables views')
    parser.add_argument('--verified-empty-record',help='Independent verified_empty_region_v1 entry survey JSON; requires verified-empty policy')
    parser.add_argument('--prepick-replans',type=int,default=0,
        help='Explicit bounded new complete plans after terminal pre-pick map/native refusal (0..2)')
    parser.add_argument('--safe-skip-control',choices=('prepick','held-return','held-binding-refusal'),help='Explicit non-scored skip control; never enables automatic retries.')
    parser.add_argument('--safe-skip',action='store_true',help='Use the shared terminal/empty/recovery/feeder skip protocol on failure.')
    workload = parser.add_mutually_exclusive_group()
    workload.add_argument('--box-count', type=int,
        help='Autonomous cycles in one map epoch (>= 1, default 1).')
    workload.add_argument('--until-saturation', action='store_true',
        help=f'Continue until refusal or cancellation. Requires --start and --failure-hold-s {FAILURE_HOLD_SECONDS}.')
    parser.add_argument('--three-box',action='store_true',help='Three autonomous placements in one map epoch; requires failure capture')
    parser.add_argument('--first-placement-task', choices=('floor', 'stack'),
                        help='First observed placement layer for the two-box G1 survey workload')
    parser.add_argument('--capture-operation',action='store_true',
        help='Persist source clouds/TF before map initialization, bounded to768MiB; requires failure hold')
    parser.add_argument('--eval-declared-size',action='store_true',
        help='Eval fixture only: witness that detections carry the spawner\'s declared size '
             '(the launch argument eval_declared_size must be on); requires start, receipts are labelled '
             'eval_perfect_geometry and the run is never a perception result')
    args = parser.parse_args(argv)
    if args.until_saturation:
        if args.capture_operation:
            parser.error('--until-saturation uses bounded per-release capture and excludes --capture-operation')
        if not args.start or args.three_box or args.safe_skip:
            parser.error('--until-saturation requires --start and excludes --three-box and --safe-skip')
        try:
            require_saturation_hold(sys.argv[1:] if argv is None else argv)
        except ValueError as error:
            parser.error(str(error))
    elif args.box_count is None:
        args.box_count = 1
    elif args.box_count < 1:
        parser.error('box count must be >= 1')
    if args.first_placement_task and (not args.start or args.three_box or args.box_count != 2
            or args.map_initialization != 'observed-only' or not args.entry_survey_config
            or args.entry_survey_only or args.eval_declared_size):
        parser.error('first-placement-task requires an observed-only two-box survey')
    from luggage_sim_runtime.skip_diagnostic import require_control_options
    try:
        require_control_options(args.safe_skip_control, start=args.start,
            safe_skip=args.safe_skip, box_count=args.box_count, three_box=args.three_box)
    except ValueError as error:
        parser.error(str(error))
    if args.entry_survey_only and (not args.start or not args.entry_survey_config or args.three_box or args.box_count != 1):
        parser.error('entry-survey-only requires start and survey config, with no multi-box workload')
    if bool(args.verified_empty_record) != (args.map_initialization == 'verified-empty'):
        parser.error('verified-empty policy and verified-empty-record must be supplied together')
    if not 0 <= args.failure_hold_s <= 60:parser.error('failure hold must be within 0..60 seconds')
    if not 0 <= args.prepick_replans <= 2:parser.error('prepick replans must be within 0..2')
    if args.capture_operation and args.failure_hold_s<=0:parser.error('operation capture requires failure hold')
    if args.eval_declared_size and not args.start:parser.error('declared-size fixture requires start')
    if (args.until_saturation or args.box_count > 2) and args.failure_hold_s <= 0:
        parser.error('capacity workload requires failure capture')
    if args.three_box and args.box_count!=1:parser.error('three-box sets its own placement count')
    if args.three_box and (args.failure_hold_s<=0 or args.capture_operation):
        parser.error("three-box requires failure hold and uses bounded per-box exploration capture")
    return args


def main():
    args = parse_args()
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, interrupt_driver)
    signal.signal(signal.SIGTERM, interrupt_driver)
    node = OperationSimDriver(args)
    executor = MultiThreadedExecutor(num_threads=4);executor.add_node(node)
    thread = threading.Thread(target=executor.spin,daemon=True);thread.start()
    try:
        result = node.run()
    finally:
        executor.shutdown();thread.join(timeout=5.);node.destroy_node();rclpy.try_shutdown()
    raise SystemExit(result)


if __name__=='__main__':
    main()
