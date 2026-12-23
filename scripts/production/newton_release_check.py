"""Replay a controlled single-carryon Newton session against its raw contact stream."""
import argparse
import json
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from ament_index_python.packages import get_package_share_directory
from scipy.spatial.transform import Rotation
from rclpy.serialization import deserialize_message
from std_srvs.srv import Trigger

from luggage_description.suction_contact_model import load_suction_contact_model
from luggage_msgs.srv import VacuumCommandV2
from luggage_newton.assets import require_release, verify_recorded_release
from luggage_newton.contact_surface import ContactSurface, SUCTION_GAP_TOLERANCE_M
from luggage_newton.inputs import RELEASE, checked, digest, fixture
from luggage_newton.reference import read_step
from luggage_newton.rigid import RigidHold
from luggage_newton.runtime_audit import check_counts
from luggage_newton.session import Session
from luggage_newton.step_trace import iter_steps, step_trace_files
from luggage_newton.vacuum import FRAME, check_switch, tool
from luggage_planning.attachment.vacuum_gate import VacuumGate
from luggage_planning.deploy.hardware_place_planning import attachment_from_response
from luggage_planning.motion.offline_ik import Urdf
from research.newton_scene import drop, settle
from research.newton_scene.body_balance import balance
from research.newton_scene.control_audit import load, require
from research.newton_scene.motion_clearance import MeshDistances, surfaces
from research.newton_scene.motion_replay import ArmScene, check_joints, model_inputs
from research.newton_scene.pickup_support import mesh_vertices, prepare

ROUTES = dict(empty=[1], lift=[1, 2, 3, 4], cancel=[1, 2, 3, 4, 5], loss=[1, 2, 3],
              cycle=[1, 2, 3, 4, 5, 6, 7, 8, 7, 6, 5, 4, 0])
OPS = dict(empty=[None], cancel=['attach', 'cancel_held'], loss=['attach', 'drop'],
           lift=['attach', 'release'], cycle=['attach', 'release'])


def check_hashes(folder):
    root = folder.parent
    pins = {}
    for line in (root/'SHA256SUMS').read_text().splitlines():
        pin, name = line.split('  ', 1)
        require(name not in pins, 'ambiguous evidence')
        pins[name] = pin
    files = ['manifest.json', 'hello.json', 'graph.json', 'fjt.json', *step_trace_files(folder), 'contacts.bin',
             'platform.json', 'pickup_platform.stl', 'runtime_counts.json', 'vacuum.jsonl']
    for name in ['manifest.json', 'teardown.json', *(f'{folder.name}/{f}' for f in files)]:
        checksum = sha256()
        with (root/name).open('rb') as stream:
            for block in iter(lambda: stream.read(1024**2), b''):
                checksum.update(block)
        require(pins.get(name) == checksum.hexdigest(), f'changed evidence {name}')
    require(load(root/'teardown.json') == dict(residuals=[], pidfile=False), 'unclean teardown')


def inputs(folder, assets, ms):
    check_hashes(folder)
    m = load(folder/'manifest.json')
    h = load(folder/'hello.json')
    verify_recorded_release(m, h)
    run = load(folder.parent/'manifest.json')
    info, kernels = fixture(assets, ms)
    require(h['newton'] == '1.6.1' and h['warp'] == '1.17.0' and h['gpu'] == 'NVIDIA GeForce RTX 5090'
            and m['reference'] == 'kamino-raw-v1' and run['exit_code'] == 0, 'runtime')
    require(run['commit'] == m['revision'] and not m['dirty'] and not run['dirty']
            and run['capture_complete'] and m['capture_complete'] and not m['residuals_after']
            and m['exit_code'] == m['teardown_exit_code'] == 0 and m['outcome'] == 'CYCLE_CAPTURED'
            and m['engine'] == 'newton' and m['domain'] == 88 and m['stage'] == '09'
            and m['dt_ms'] == ms and m['pid'] == h['bridge'] and h['dt_ns'] == ms*1000000
            and h['solver'] == 'SolverKamino' and h['kernels'] == kernels
            and m['release'] == h['release'] == RELEASE, 'incomplete or foreign world')
    check_counts(folder, h, 0)
    spec = checked(folder/'platform.json', h['platform_sha256'])
    deck = spec['floor_path']
    with TemporaryDirectory() as tmp:
        expected, _ = prepare(assets, Path(tmp), ms)
    require(h['initial'] == np.float32(expected['release']).tolist()
            and spec['sha256'][deck] == expected['sha256'][expected['floor_path']]
            and all(spec[k] == v for k, v in expected.items()
                    if k not in ('floor_path', 'uld', 'sha256', 'candidate_sha256')),
            'unapproved platform geometry or parameters')
    require(spec['uld'] == [*info['uld'], deck]
            and spec['sha256'] == h['loaded'] == {**info['sha256'], deck: digest(folder/'pickup_platform.stl')}
            and h['arrival'] == dict(model_name=f"carryon_{h['epoch']}_1", generation=1),
            'wrong physical model')
    return m, h, spec, info['uld'].index(info['floor_path']) + 1


def decode(data, key, msg):
    return deserialize_message(bytes.fromhex(data[key]), msg)


def receipts(case, probe, events, arrival):
    expected = OPS[case]
    require(len(probe['receipts']) == len(events) == len(expected), 'missing service receipt')
    signal = [False] + [op in ('attach', 'cancel_held') for op in expected]
    require([s['held'] for s in probe['signals']] == [s['on'] for s in probe['signals']] == signal,
            'vacuum feedback')
    times = [s['ns'] for s in probe['signals']]
    require(all(a < b for a, b in zip(times, times[1:])), 'reordered vacuum feedback')
    timings = []
    for i, (op, caller, server) in enumerate(zip(expected, probe['receipts'], events)):
        require(server.get('switch', {}).get('operation') == op and
                server['before_mask'] == ('held' if signal[i] else 'empty') and
                server['mask'] == ('held' if signal[i+1] else 'empty'), 'unexpected ownership')
        require(caller['start'] <= server['start_ns'] <= server['end_ns'] <= caller['end'],
                'unbound service time')
        require(times[i] <= caller['start'] <= times[i+1], 'stale vacuum feedback')
        timings.append(dict(op=op, feedback_ms=(times[i+1]-caller['start'])/1e6,
                            response_ms=(caller['end']-caller['start'])/1e6,
                            switch_ms=server.get('switch', {}).get('duration_ns', 0)/1e6))
        if op in ('cancel_held', 'drop'):
            path = 'loss' if op == 'drop' else op
            require(caller['path'] == '/newton_world/'+path and
                    deserialize_message(bytes.fromhex(caller['response']), Trigger.Response).success,
                    'fault not acknowledged')
            continue
        req = decode(caller, 'request', VacuumCommandV2.Request)
        resp = decode(caller, 'response', VacuumCommandV2.Response)
        require(caller['path'] == '/vacuum/command_v2'
                and req == decode(server, 'request', VacuumCommandV2.Request)
                and resp == decode(server, 'response', VacuumCommandV2.Response)
                and req.box_id == arrival['model_name'] and req.generation == arrival['generation']
                and req.scene_revision == RELEASE and req.enable == (i == 0)
                and req.request_id == ('release' if i else 'attach') and resp.success == bool(op)
                and resp.has_measured_attachment == (op == 'attach'), 'unbound vacuum receipt')
        if op == 'attach':
            identity = resp.measured_grasp.identity
            measured = attachment_from_response(resp, request_id=req.request_id, box_id=req.box_id,
                                                generation=req.generation, scene_revision=RELEASE)
            box = req.measured_box
            require(identity.stamp_ns == server['switch']['sim_ns'] and identity.time_basis == 'scene'
                    and identity.contract_version == 2 and identity.length_unit == 'm'
                    and box.id == req.box_id and measured.box_wdh == (box.width, box.depth, box.height),
                    'wrong measured grasp')
    return timings


def dynamic(spec, shapes, initial, rows, raw, floor=None):
    cfg = dict(spec, shape_receipt=shapes, gravity_m_s2=[0., 0., spec['gravity_m_s2']])
    states = np.array([initial+[0]] + [r['pose']+r['twist']+[0] for r in rows])
    states[:-1, 13] = [len(c) for c in raw]
    contacts = np.vstack(raw)
    result = balance(cfg, states, contacts)
    require(len(contacts) and result['passed'], f'free body balance {result}')
    impulse = np.zeros((len(rows), 3))
    np.add.at(impulse, np.repeat(np.arange(len(rows)), states[:-1, 13].astype(int)),
              contacts[:, 13:16]*cfg['dt'])
    result.update(steps=len(rows), contacts=len(contacts),
                  peak_impulse_Ns=float(np.linalg.norm(impulse, axis=1).max()),
                  first_impulse_Ns=impulse[0].tolist())
    if floor is not None:
        n = round(120/cfg['dt'])
        with TemporaryDirectory() as tmp:
            path = Path(tmp)
            window = states[:n+1].copy()
            window[-1, 13] = 0
            window.astype('<f4').tofile(path/'steps.bin')
            contacts[:int(window[:, 13].sum())].tofile(path/'contacts.bin')
            drop.analyze(path, dict(cfg, steps=n))
            with np.load(path/'steps.npz') as trace, np.load(path/'contacts.npz') as forces:
                q = settle.analyze(dict(trace), dict(forces), cfg['dt'], floor, shape_count=len(cfg['uld']))
        require(q['passed'], f'unstable release {q}')
        result['settle'] = q
    return result


def motion(case, probe, trace, dt, assets, base):
    events, samples = probe['events'], probe['samples']
    require([e['i'] for e in events] == ROUTES[case], 'wrong route')
    require(len(samples) > 1, 'no joint feedback')
    stamps = [s['t'] for s in samples]
    require(stamps[0] > 0 and stamps[0] % 10000000 == 0 and np.all(np.diff(stamps) == 10000000),
            'joint clock')
    period = round(dt*1e9)
    for s in samples:
        r = trace[s['t']//period-1]
        require(s['q'] == r['q'] and s['dq'] == r['dq'], 'joint feedback')
    feedback = {s['t']: s for s in samples}
    for i, e in enumerate(events):
        sample = e['actual']
        require(sample == feedback.get(sample['t'])
                and (not i or events[i-1]['actual']['t'] < sample['t']), 'unknown endpoint')
        if i == len(events)-1 and case in ('cancel', 'loss'):
            require(e['status'] == 5 and e['action'] == case, 'missing cancel')
        else:
            require(e['status'] == 4 and e['code'] == 0
                    and np.max(np.abs(np.subtract(e['target'], sample['q']))) < .01, 'missed endpoint')
    q = np.asarray([r['q'] for r in trace])
    v = np.asarray([r['dq'] for r in trace])
    arm = Urdf((assets/'fk/scene.urdf').read_text())
    check_joints(q, arm.joint_limits())
    path = arm.path_to(FRAME)
    for i, r in enumerate(trace):
        if not i or r['q'] != trace[i-1]['q']:
            expected = arm.tcp(r['q'], path)
        observed = base @ r['tcp']
        require(np.linalg.norm(expected[:3, 3]-observed[:3, 3]) <= 1e-6
                and np.linalg.norm(expected[:3, :3]-observed[:3, :3]) <= 2e-6, f'wrong tool FK {i+1}')
    a = np.diff(v, axis=0)/dt
    require(np.isfinite(q).all() and np.abs(v).max() <= 1.57 and np.abs(a).max() <= 3.14
            and not v[-round(1/dt):].any(), 'joint limits or final hold')
    if case == 'cycle':
        require((len(trace)*period-events[-1]['actual']['t']) >= 120000000000
                and np.max(np.abs(q[0]-q[-1])) < .01, 'missing return or free tail')
    return dict(peak_rad_s=np.abs(v).max(), peak_rad_s2=np.abs(a).max(),
                peak_rad_s3=np.abs(np.diff(a, axis=0)/dt).max(), joint_samples=len(samples))


def phase(case, seq, first, last):
    if seq <= first or case == 'empty':
        return 'PICKUP'
    if seq <= last or case == 'cancel':
        return 'HELD'
    return 'DROPPED' if case == 'loss' else 'RELEASED'


def read(folder, session, spec, arrival, case, first, last, scene, fixed):
    trace, raw = [], []
    with (folder/'contacts.bin').open('rb') as contacts:
        for seq, r in enumerate(iter_steps(folder), 1):
            session.check(r, 'state', seq)
            held = r['phase'] == 'HELD'
            require(r['arrival'] == arrival and r['phase'] == phase(case, seq, first, last)
                    and r['mask'] == ('held' if held else 'empty')
                    and ('held_candidates' in r) == held, f'ownership step {seq}')
            require(('target' in r) == (seq > 1 and (seq-1)*session.identity['dt_ns'] % 10000000 == 0),
                    f'control tick {seq}')
            hit = scene.inspect(r)
            require(hit == r['clearance'] and hit['gap_m'] > 0, f'arm clearance step {seq}')
            if held:
                pose = np.eye(4)
                pose[:3, :3] = Rotation.from_quat(r['pose'][3:]).as_matrix()
                pose[:3, 3] = r['pose'][:3]
                gap = fixed.closest({'carryon': scene.container @ pose})
                require(gap == r['payload_clearance'] and gap['gap_m'] > 0 and r['contacts'] == 0,
                        f'payload clearance step {seq}')
            raw.append(read_step(contacts, r, len(spec['uld'])+1, spec['contact_max']))
            r['tcp'] = r.pop('base_fk')[FRAME]
            trace.append(r)
        require(not contacts.read(1), 'extra contacts')
    return trace, raw


def check_deck(spec, rows):
    cargo, deck = (mesh_vertices(p, spec['sha256'][p]) for p in (spec['cargo'], spec['floor_path']))
    low, high = deck.min(axis=0), deck.max(axis=0)
    radius = np.linalg.norm(cargo, axis=1).max()
    gaps = []
    for r in rows:
        centre = np.asarray(r['pose'][:3])
        if np.any(centre < low-radius) or np.any(centre > high+radius):
            continue
        vertices = Rotation.from_quat(r['pose'][3:]).apply(cargo)+centre
        if np.all(vertices[:, :2].min(0) <= high[:2]) and np.all(vertices[:, :2].max(0) >= low[:2]):
            gaps.append(vertices[:, 2].min()-high[2])
    require(gaps and min(gaps) >= -.0004, 'held body penetrated pickup deck')
    return min(gaps)


def momentum(spec, state):
    rotation = Rotation.from_quat(state['pose'][3:])
    v = np.array(state['twist'])
    p = spec['mass_kg']*v[:3]
    spin = rotation.apply(rotation.inv().apply(v[3:])*spec['inertia_kg_m2'])
    return dict(linear_Ns=p.tolist(), angular_Nms=(spin+np.cross(state['pose'][:3], p)).tolist())


def audit(folder, assets):
    require_release(assets, load(folder/'manifest.json')['newton_assets_sha256'])
    case = folder.name.rstrip('0123456789')
    ms = int(folder.name[len(case):])
    m, h, spec, floor = inputs(folder, assets, ms)
    graph = load(folder/'graph.json')
    require(graph['clocks'] == 1 and graph['controllers'] == {
        'joint_state_broadcaster': 'active', 'elfin_arm_controller': 'active'}, 'controller graph')
    probe = load(folder/'fjt.json')
    events = [json.loads(line) for line in (folder/'vacuum.jsonl').read_text().splitlines()]
    timings = receipts(case, probe, events, h['arrival'])
    start, end = events[0]['seq'], events[-1]['seq']
    session = Session(h['world'], h['epoch'], h['dt_ns'])
    scene = ArmScene(assets)
    geometry = {k: v for k, v in surfaces(*model_inputs(assets)) if k in ('uld', 'carryon', 'pedestal')}
    fixed = MeshDistances(geometry, [('carryon', 'uld'), ('carryon', 'pedestal')])
    trace, raw = read(folder, session, spec, h['arrival'], case, start, end, scene, fixed)
    require(len(trace) == m['steps'] and 0 < start <= end < len(trace)
            and (case == 'empty' or end > start), 'short trace')
    for event in events:
        seq = event['seq']
        require(trace[seq-1]['received_ns'] <= event['start_ns'] <= event['end_ns']
                <= trace[seq]['received_ns'], 'event outside acknowledged boundary')
    endpoints = [e['actual']['t'] for e in probe['events']]
    require(trace[start-1]['sim_ns'] >= endpoints[0 if case == 'empty' else 1],
            'premature vacuum request')
    if case == 'cycle':
        require(endpoints[6] < trace[end-1]['sim_ns'] < endpoints[7]
                and probe['events'][7]['action'] == 'release', 'release outside placement')
    result = dict(case=folder.name, steps=len(trace), revision=m['revision'], timing=timings,
                  min_gap_m=min(r['clearance']['gap_m'] for r in trace),
                  rtf=(len(trace)-1)*ms*1e6/(trace[-1]['received_ns']-trace[0]['received_ns']),
                  motion=motion(case, probe, trace, spec['dt'], assets, scene.base))
    base = np.linalg.inv(scene.container) @ scene.base

    def tcp(r):
        return tool(base, r['tcp'], r['tcp_velocity'])

    model = load_suction_contact_model(Path(get_package_share_directory('luggage_description'))/'config/suction_contact_model.yaml')
    surface = ContactSurface.load(assets, ms, model)
    at = trace[start-1]
    gap, plate = surface.gaps(at['pose'][:3], at['pose'][3:], tcp(at))
    require(gap == events[0]['gap_m'] and plate == events[0]['plate_m'] and plate > 0
            and at['contacts'] and max(map(abs, at['dq'])) <= 1.e-5, 'unsupported pickup')
    require(np.all(raw[start-1][:, 1] == len(spec['uld'])) and raw[start-1][:, 15].sum() > 0,
            'missing platform support')
    # Legacy receipts required a zero crossing. Never accept a run-selected limit.
    tolerance = 0.
    if 'suction_gap_tolerance_m' in events[0]:
        require(events[0]['suction_gap_tolerance_m'] == SUCTION_GAP_TOLERANCE_M,
                'unexpected suction tolerance')
        tolerance = SUCTION_GAP_TOLERANCE_M
    result.update(gap_m=gap, plate_m=plate, suction_gap_tolerance_m=tolerance)
    cut = len(trace) if case == 'empty' else start
    initial = np.float32(spec['release']).tolist()+[0.]*6
    result['pickup'] = dynamic(spec, h['shapes'], initial, trace[:cut], raw[:cut])
    if case == 'empty':
        require(gap > tolerance and 'switch' not in events[0] and
                all(r.get('target', at['q']) == at['q'] for r in trace[start:]), 'unconfirmed motion')
        return result
    require(-.003 < gap <= tolerance and any(
            surface.gaps(r['pose'][:3], r['pose'][3:], tcp(r))[0] > tolerance
            for r in reversed(trace[:start-1])), 'no contact crossing')
    for event in events:
        seq = event['seq']
        r = trace[seq-1]
        session.check(event['switch'], 'switched', seq)
        check_switch(r, tcp(r), event['switch'])
        result.setdefault('handoffs', []).append({
            k: momentum(spec, event['switch'][k]) for k in ('prior', 'before', 'after')})
    size = (.55, .4, .25)
    tool_at_contact = tcp(at)
    gate = VacuumGate().evaluate(tool_at_contact.position_m, tool_at_contact.orientation_xyzw,
                                 at['pose'][:3], size, 8., np.linalg.norm(size)/2)
    require(gate.ok and gate.reason == events[0]['gate'], 'vacuum gate')
    require(np.array_equal(events[0]['impulse_Ns'], 8.*np.subtract(
        events[0]['switch']['before']['twist'][:3], at['twist'][:3])), 'attachment impulse')
    hold = RigidHold(tcp(at), at['pose'])
    held = trace[start:] if case == 'cancel' else trace[start:end]
    for r in held:
        require(hold.sample(tcp(r)) == (r['pose'], r['twist']), f"held pose {r['seq']}")
    result.update(payload_gap_m=min(r['payload_clearance']['gap_m'] for r in held),
                  lift_m=max(r['pose'][2] for r in held)-at['pose'][2])
    require(result['lift_m'] > 0, 'no lift')
    if case in ('cancel', 'loss'):
        held_at = trace[end-1]['q']
        require(all(r.get('target', held_at) == held_at for r in trace[end:]), 'continued after fault')
    result['deck_gap_m'] = check_deck(spec, held)
    if case != 'cancel':
        release = trace[end-1]
        twist = release['twist']
        if case == 'cycle':
            require(np.linalg.norm(twist[:3]) > 0 and np.linalg.norm(twist[3:]) > 0,
                    'stationary release')
        result.update(release_pose=release['pose'], release_twist=twist,
                      free_ms=(trace[end]['received_ns']-probe['receipts'][-1]['start'])/1e6,
                      free=dynamic(spec, h['shapes'], release['pose']+twist, trace[end:], raw[end:],
                                   floor if case == 'cycle' else None))
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('case', type=Path, nargs='+', help='Case directory under a sealed run')
    parser.add_argument('--assets', type=Path, required=True, help='Newton asset package root')
    args = parser.parse_args()
    for folder in args.case:
        print(json.dumps(audit(folder, args.assets), allow_nan=False), flush=True)
