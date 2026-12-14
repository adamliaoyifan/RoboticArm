"""Opt-in synchronous broker for the C++ decision core's two free-motion legs."""
from dataclasses import dataclass
import json
import os
from pathlib import Path
import select
import shlex
import socket
import struct
from tempfile import TemporaryDirectory
import time
import yaml

from .curobo_peer import (ASSETS_SHA, BINDING_SHA, NATIVE_SHA, PEER_REVISION, SOURCE_SHA,
                          VerifiedPeer, binding_sha256, load_motion_binding)
from .curobo_proposal import ProposalAdapter
from .curobo_sections import solve_leg
from .gpu_pair_index import PAIR_MODULE_SHA
from .evidence import EvidenceStore, atomic_bytes, atomic_json, drop_empty_log, sha256

__all__ = ['CuroboConfig', 'MotionBroker', 'binding_sha256', 'load_motion_binding']


@dataclass(frozen=True)
class CuroboConfig:
    peer_root: Path
    robot_config: Path
    gpu_python: Path


def _remaining(deadline):
    left = deadline - time.monotonic()
    if left <= 0:
        raise TimeoutError('CUROBO_DEADLINE')
    return left


def _read(channel, count, deadline):
    data = bytearray()
    while len(data) < count:
        channel.settimeout(_remaining(deadline))
        block = channel.recv(count - len(data))
        if not block:
            raise RuntimeError('CUROBO_CHANNEL_CLOSED')
        data.extend(block)
    return bytes(data)


class MotionBroker:
    """One owner services each request to completion before reading CLI output."""

    def __init__(self, config, folder, urdf, srdf):
        self.folder = folder / 'motion'
        self.folder.mkdir()
        self.scenes = EvidenceStore(self.folder / 'scenes')
        self.temp = TemporaryDirectory()
        self.worker = self.channel = None
        self.sequence = 0
        self.probe = os.environ.get('LUGGAGE_TRAJECTORY_PROBE') == '1'
        try:
            peer = VerifiedPeer(config.peer_root, config.robot_config, urdf, Path(self.temp.name))
            if sha256(peer.xml.encode() + Path(srdf).read_bytes()) != NATIVE_SHA:
                raise ValueError('CUROBO_NATIVE_MODEL_DRIFT')
            self.adapter = ProposalAdapter(peer)
            self.binding = peer.binding
            launcher = Path(self.temp.name) / 'launch'
            entry = Path(__file__).with_name('gpu_pair_index.py')
            args = [str(config.gpu_python.resolve(strict=True)), '-B']
            if self.probe:
                args.extend([str(entry.with_name('trajectory_ledger.py')), '--trace-worker',
                             str((self.folder / 'worker_events.jsonl').resolve())])
            command = shlex.join([*args, str(entry)])
            launcher.write_text('#!/bin/sh\nexec ' + command + ' "$@"\n')
            launcher.chmod(0o700)
            self.client = peer.port.GPUCarryClient(launcher, log=self.folder / 'worker.log')
            self.client._start()
            self.worker = self.client.process
            atomic_json(self.folder / 'binding.json', dict(
                binding=self.binding, motion_binding_sha256=BINDING_SHA, model_sha256=NATIVE_SHA,
                peer_revision=PEER_REVISION, sources_sha256=SOURCE_SHA, assets_sha256=ASSETS_SHA,
                peer_root=str(config.peer_root), robot_config=str(config.robot_config),
                gpu_python=str(config.gpu_python), worker_pid=self.worker.pid,
                pair_module_sha256=PAIR_MODULE_SHA, pair_entry_sha256=sha256(entry.read_bytes())))
        except BaseException:
            self.close()
            raise

    def connect(self):
        self.channel, child = socket.socketpair()
        return child

    def _query(self, folder, request, **options):
        if self.probe:
            from .trajectory_ledger import trace_query
            return trace_query(self.adapter.peer.port, self.client, folder, request, **options)
        return self.client.query(request, **options)

    def check_static_runtime(self):
        """Probe CUDA with only the pinned robot defaults, before any box is read."""
        begin = time.monotonic()
        peer = self.adapter.peer
        space = yaml.safe_load(peer.robot_config.read_bytes())['robot_cfg']['kinematics']['cspace']
        start = space['default_joint_position']
        goal = list(start)
        goal[0] += .05
        marker = dict(dims=[.1, .1, .1], pose=[10., 10., 10., 1., 0., 0., 0.])
        request = dict(phase='align', robot_config=str(peer.robot_config), model=self.binding,
                       joint_names=space['joint_names'], start=start, goal=goal,
                       payload=None, base_from_world=[0, 0, 0, 1, 0, 0, 0],
                       world={'cuboid': {'warmup_marker': marker}}, deadline_monotonic=begin+45.)
        request['identity'] = binding_sha256(request)
        atomic_json(self.folder / 'startup_query.json', request)
        try:
            result = self._query(self.folder, request, deadline=request['deadline_monotonic'])
            atomic_json(self.folder / 'startup_response.json', result)
            if self.client.expired_response is not None or not self.adapter.response(request, result)['success']:
                raise RuntimeError('CUDA_STATIC_PROBE_FAILED')
        finally:
            atomic_json(self.folder / 'startup_time.json', dict(elapsed_s=time.monotonic()-begin,
                        scope='startup only, synthetic marker and robot default, no decision inputs'))

    def close(self):
        if self.channel is not None:
            self.channel.close()
            self.channel = None
        try:
            if self.worker is not None:
                worker, self.worker = self.worker, None
                self.client.close()
                atomic_json(self.folder / 'teardown.json', dict(pid=worker.pid, exit_code=worker.returncode))
        finally:
            drop_empty_log(self.folder / 'worker.log')
            self.temp.cleanup()

    def serve(self, outer, deadline):
        self.sequence += 1
        folder = self.folder / f'query-{self.sequence:05d}'
        folder.mkdir()
        try:
            sizes = _read(self.channel, 8, deadline)
            meta_size, scene_size = struct.unpack('!II', sizes)
            if not (0 < meta_size <= 2 << 20 and 0 < scene_size <= 32 << 20):
                raise ValueError('CUROBO_FRAME_SIZE')
            metadata = _read(self.channel, meta_size, deadline)
            scene = _read(self.channel, scene_size, deadline)
            identity = sha256(metadata + scene)
            atomic_bytes(folder / 'query.json', metadata)
            scene_name = sha256(scene) + '.cdr'
            if scene_name not in self.scenes.inventory:
                self.scenes.cdr(scene_name, scene)
            atomic_json(folder / 'scene.json', self.scenes.inventory[scene_name])
            request = self.adapter.request(metadata, scene, identity, outer)
            deadline = min(deadline, request['deadline_monotonic'])
            request['deadline_monotonic'] = deadline
            atomic_bytes(folder / 'request.json', json.dumps(request, allow_nan=False).encode())
            def solve(part, index):
                dest = folder
                if index is not None:
                    dest = folder / f'section-{index}'
                    dest.mkdir()
                    changes = {key: value for key, value in part.items() if value is not request[key]}
                    atomic_json(dest / 'request_delta.json', changes)
                _remaining(deadline)
                result = self._query(dest, part, deadline=deadline,
                                     cancelled=lambda: bool(select.select([self.channel], [], [], 0)[0]))
                if self.client.expired_response is not None:
                    raise TimeoutError('CUROBO_DEADLINE')
                atomic_bytes(dest / 'worker.json', json.dumps(result, allow_nan=False).encode())
                return self.adapter.response(part, result)

            response = solve_leg(request, solve)
            raw = json.dumps(response, allow_nan=False, separators=(',', ':')).encode()
            if len(raw) > 4 << 20:
                raise ValueError('CUROBO_RESPONSE_SIZE')
            atomic_bytes(folder / 'response.json', raw)
            self.channel.settimeout(_remaining(deadline))
            self.channel.sendall(struct.pack('!I', len(raw)) + raw)
        except Exception as error:
            self.close()
            atomic_json(folder / 'failure.json', dict(error=type(error).__name__, reason=str(error)))
            raise RuntimeError('CUROBO_TRANSPORT:' + str(error)) from error
