#!/usr/bin/python3
"""Preview measured packing after manual scanning. Commands are JSON lines on stdin."""
import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
import select
import sys
from time import monotonic
from uuid import uuid4

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.serialization import serialize_message

from luggage_planning.deploy.manual_handoff import (
    encode, export_scan, snapshot_artifacts, source_receipt, target_report, write_handoff,
)
from luggage_planning.deploy.manual_preview import PreviewPorts


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-dir', required=True, type=Path, help='H1 hardware packing run directory')
    parser.add_argument('--out', required=True, type=Path, help='Fresh manual-session directory')
    parser.add_argument('--operator-id', required=True)
    parser.add_argument('--scene-sha256', required=True)
    parser.add_argument('--calibration-sha256', required=True, help='Approved expanded robot_description SHA256')
    parser.add_argument('--target', required=True, type=int, nargs=6, metavar=('X0','Y0','Z0','X1','Y1','Z1'),
                        help='Half-open native O grid bounds in XYZ index order')
    parser.add_argument('--placement-mode', required=True, choices=['floor', 'stack'])
    parser.add_argument('--stationary-window-ms', required=True, type=int)
    parser.add_argument('--stationary-tolerance-rad', required=True, type=float)
    parser.add_argument('--max-age-ms', required=True, type=int)
    parser.add_argument('--prepare-budget-s', required=True, type=float)
    parser.add_argument('--candidate-limit', type=int, help='Defaults to the packing launch candidate limit')
    parser.add_argument('--service-timeout-s', default=10., type=float)
    args = parser.parse_args()
    if args.candidate_limit is None:
        launch = json.loads((args.run_dir / 'launch.json').read_bytes())
        # Historical launch receipts predate the shared operation profile.
        args.candidate_limit = int(launch.get('resolved', {}).get('operation_candidate_limit', 8))
    if (not args.operator_id.strip() or not 0 < args.stationary_window_ms <= args.max_age_ms
            or not math.isfinite(args.stationary_tolerance_rad) or args.stationary_tolerance_rad < 0
            or not 1 <= args.candidate_limit <= 32
            or any(not math.isfinite(v) or v <= 0 for v in (args.service_timeout_s, args.prepare_budget_s))):
        parser.error('Finite, positive time budgets, a measured stationarity bound and operator are required')
    args.region = [args.target[:3], args.target[3:]]
    return args


class Session:
    def __init__(self, ports, args):
        self.ports, self.args = ports, args
        self.scan = ports.open(monotonic() + args.service_timeout_s)
        self.challenge = uuid4().hex
        self.events = args.out/'events.jsonl'
        self.emit(**asdict(self.scan))

    def emit(self, **values):
        row = dict(phase=self.scan.phase, session_id=self.scan.session_id, owner_id=self.scan.owner_id,
                   epoch=self.scan.epoch, challenge_id=self.challenge, now_ns=self.ports.now())
        row.update(values)
        with self.events.open('ab') as stream:
            stream.write(encode(row) + b'\n')
        print(encode(row).decode(), flush=True)

    def command(self, cmd):
        scan, args, ports = self.scan, self.args, self.ports
        deadline = monotonic()+args.service_timeout_s
        action = cmd['command']
        if action == 'rescan':
            scan.rescan(ports.now(), scan.baseline_observed_revision)
            self.challenge = uuid4().hex
            self.emit()
            return
        if action in ('status', 'snapshot'):
            owner, calibration, validity = ports.identity(deadline)
            if (owner != scan.owner_id or calibration != scan.calibration_sha256 or str(validity.epoch) != scan.epoch):
                raise ValueError('SESSION_AUTHORITY_CHANGED')
            try:
                snapshot = ports.capture(scan, uuid4().hex, deadline)
            except (ValueError, RuntimeError, TimeoutError) as error:
                self.emit(validity=validity.state, reason=str(error))
                return
            destination = None
            if action == 'snapshot':
                integration = ports.integrated_receipt(scan, snapshot)
                destination = args.out / ('scan-' + uuid4().hex)
                export_scan(destination, scan, snapshot, serialize_message(integration))
            self.emit(validity=validity.state, source=source_receipt(snapshot.source),
                      snapshot=str(destination) if destination else None, target=target_report(snapshot.volume, args.region))
            return
        if action != 'preview' or scan.phase not in ('MANUAL_SCAN', 'RESCAN'):
            raise ValueError('EXPLICIT_SCAN_PREVIEW_REQUIRED')
        if (cmd['session_id'] != scan.session_id or cmd['operator_id'] != scan.operator_id
                or cmd['challenge_id'] != self.challenge):
            raise ValueError('NEW_OPERATOR_CONFIRMATION_REQUIRED')
        control = dict(cmd, owner_id=scan.owner_id, epoch=scan.epoch, issued_ns=ports.now())
        self.challenge = uuid4().hex
        request = uuid4().hex
        folder = args.out/request
        folder.mkdir()
        files = {'control.json': encode(control)}
        began = monotonic()
        self.emit(phase='HANDOFF', request_id=request)
        try:
            owner, calibration, validity = ports.identity(deadline)
            captured = ports.capture(scan, request, deadline)
            snapshot = snapshot_artifacts(captured)
            files.update(snapshot)
            files['validity.cdr'] = serialize_message(validity)
            files['integration.cdr'] = serialize_message(ports.integrated_receipt(scan, captured))
            _, samples = ports.measured_joints()
            files['handoff_joints.json'] = encode(samples)
            files['handoff_scene.cdr'] = serialize_message(ports.scene(deadline))
            report = scan.admit(captured, control, owner_id=owner, calibration_sha256=calibration,
                valid=validity.state == 'VALID' and str(validity.epoch) == scan.epoch
                      and validity.generation == captured.source.validity_generation,
                now_ns=ports.now(), age_ns=args.max_age_ms*10**6, region=args.region)
            files['target.json'] = encode(report)
            self.emit(target=report, source=source_receipt(captured.source), request_id=request,
                      handoff_s=monotonic()-began)
            if scan.phase == 'RESCAN':
                return
            receipt = ports.preview(scan, captured, request, files,
                                    monotonic()+args.service_timeout_s+args.prepare_budget_s)
            evidence = {k:v for k,v in files.items() if k not in snapshot}
            destination = folder/'handoff'
            write_handoff(destination, receipt, captured, evidence)
            scan.phase, scan.preview = 'PREVIEW_READY', destination
            self.emit(preview=str(destination), request_id=request, plan_digest=receipt['plan_digest'])
        finally:
            if scan.phase != 'PREVIEW_READY':
                for name, raw in files.items():
                    (folder/name).write_bytes(raw)


def main():
    args = arguments()
    args.out.mkdir(parents=True, exist_ok=False)
    rclpy.init(args=[])
    node = rclpy.create_node('manual_handoff', use_global_arguments=False)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    session = None
    try:
        ports = PreviewPorts(node, executor, args)
        session = Session(ports, args)
        while rclpy.ok():
            executor.spin_once(timeout_sec=.02)
            if not select.select([sys.stdin], [], [], 0.)[0]:
                continue
            line = sys.stdin.readline()
            if not line:
                break
            command = json.loads(line)
            if command.get('command') == 'stop':
                break
            session.command(command)
        return 0 if session.scan.phase == 'PREVIEW_READY' else 2
    except (Exception, KeyboardInterrupt) as error:
        reason = type(error).__name__ + ':' + str(error)
        if session:
            session.scan.phase = 'REFUSED'
            session.emit(reason=reason)
        else:
            print(reason, file=sys.stderr)
        (args.out/'refused.json').write_bytes(encode(dict(phase='REFUSED', reason=reason)))
        return 2
    finally:
        executor.shutdown(timeout_sec=1.)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
