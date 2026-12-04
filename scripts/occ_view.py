#!/usr/bin/env python3
"""occ_view — occupancy-map viewer for archived runs (world-anchored).

Renders the REAL container mesh (semi-transparent solid), the world ground
grid, the robot pedestal, and the OCC cells (free/unknown/occupied) inside
the container interior, plus archived view poses — so the map reads as
ULD-interior state, not a floating ground plane.

Inputs: an archived run directory containing
  - sensor_window/sensor_window_0.db3   (joint_states, receipts)
  - runtime/prepare/boundaries.jsonl    (ReadCells dumps; optional)
Output: interactive plotly HTML + optional PNG (needs kaleido).

Usage (production env):
  scripts/production/run.sh python3 scripts/occ_view.py \
    --run docs/status/evidence/<...>/coverage1 --out /tmp/occ_view.html
"""
import argparse, gzip, json, sqlite3, sys
from pathlib import Path
import numpy as np
import xml.etree.ElementTree as ET
from scipy.spatial.transform import Rotation

from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState
from uld_occ_observer.srv import ReadCells
from luggage_msgs.srv import ValidateRouteV2
from luggage_description.scene_tf_config_utils import load_scene_tf_config, resolve_scene_tf_config_path

INK, BLUE, AQUA, ORANGE, CRIT = "#0b0b0b", "#2a78d6", "#1baf7a", "#e8a020", "#d03b3b"

def load_map_cells(prep):
    bound = [json.loads(l) for l in open(prep / 'boundaries.jsonl')]
    seq = [(b['file'], b['boundary']) for b in bound if 'observer_read_cells' in b['boundary']]
    dumps = []
    for f, k in seq:
        if k.endswith('request'):
            r = deserialize_message(gzip.open(prep / f, 'rb').read(), ReadCells.Request)
            dumps.append(dict(cursor=r.cursor, pages=[]))
        elif dumps:
            dumps[-1]['pages'].append(f)
    merged, cur = [], None
    for d in dumps:
        if d['cursor'] == 0 or cur is None:
            cur = dict(pages=[]); merged.append(cur)
        cur['pages'].extend(d['pages'])
    st = bytearray(); ev = bytearray()
    for f in merged[-1]['pages']:
        r = deserialize_message(gzip.open(prep / f, 'rb').read(), ReadCells.Response)
        st.extend(r.states); ev.extend(r.evidence_sources)
    return (np.frombuffer(bytes(st), dtype=np.uint8).reshape(74, 99, 75),
            np.frombuffer(bytes(ev), dtype=np.uint8).reshape(74, 99, 75))

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run', required=True, help='archived case dir with sensor_window/ and runtime/prepare')
    ap.add_argument('--out', required=True, help='output .html path')
    ap.add_argument('--journal', help='execution journal dir with a ValidateRouteV2 request carrying the container mesh (for the solid)')
    ap.add_argument('--max-points', type=int, default=60000)
    args = ap.parse_args()
    run = Path(args.run)
    import plotly.graph_objects as go

    NX, NY, NZ, RES = 75, 99, 74, 0.02
    OX, OY, FLOOR = -0.745, -0.985, 0.53
    cfg = load_scene_tf_config(resolve_scene_tf_config_path())
    cw, crpy = None, None
    from luggage_description.scene_tf_config_utils import world_transform
    cw, crpy = world_transform(cfg, 'container_link')
    R_wc = Rotation.from_euler('xyz', crpy).as_matrix()

    # ---- OCC cells -> world ----
    S, E = load_map_cells(run / 'runtime' / 'prepare')
    zz, yy, xx = np.nonzero(S != 3)
    state = S[zz, yy, xx]
    evid = E[zz, yy, xx]
    px = OX + (xx + .5) * RES; py = OY + (yy + .5) * RES; pz = FLOOR + (zz + .5) * RES
    pw = (R_wc @ np.stack([px, py, pz])) .T + np.array(cw)
    order = np.arange(len(state))
    if len(order) > args.max_points:
        order = np.random.default_rng(0).choice(order, args.max_points, replace=False)
    pw, state, evid = pw[order], state[order], evid[order]

    # ---- container mesh solid (from archived validate request if given) ----
    fig = go.Figure()
    if args.journal:
        req_files = sorted(Path(args.journal).glob('*_request.cdr.gz')) or sorted(Path(args.journal).glob('01126_request.gz'))
        mesh = None
        for rf in req_files:
            try:
                rq = deserialize_message(gzip.open(rf, 'rb').read(), ValidateRouteV2.Request)
                obj = [o for o in rq.load_state_scenes[0].world.collision_objects if o.id == 'airport_container_real']
                if obj:
                    mesh = obj[0]; break
            except Exception:
                continue
        if mesh is not None:
            T = np.eye(4)
            T[:3, :3] = Rotation.from_quat([mesh.pose.orientation.x, mesh.pose.orientation.y,
                                            mesh.pose.orientation.z, mesh.pose.orientation.w]).as_matrix()
            T[:3, 3] = [mesh.pose.position.x, mesh.pose.position.y, mesh.pose.position.z]
            v = np.array([[a.x, a.y, a.z] for a in mesh.meshes[0].vertices])
            f = np.array([[t.vertex_indices[0], t.vertex_indices[1], t.vertex_indices[2]]
                          for t in mesh.meshes[0].triangles], dtype=int)
            vw = (T[:3, :3] @ v.T).T + T[:3, 3]
            fig.add_trace(go.Mesh3d(x=vw[:, 0], y=vw[:, 1], z=vw[:, 2], i=f[:, 0], j=f[:, 1], k=f[:, 2],
                                    color='#9aa7b5', opacity=0.16, name='ULD solid (real mesh)',
                                    hoverinfo='skip', showlegend=True))

    # ---- world ground grid ----
    gx, gy = np.meshgrid(np.linspace(-3.2, 1.6, 25), np.linspace(-1.6, 2.8, 23))
    fig.add_trace(go.Scatter3d(x=gx.ravel(), y=gy.ravel(), z=np.zeros_like(gx.ravel()),
                               mode='markers', marker=dict(size=1.6, color='#b9b6ad'),
                               name='world ground z=0 (grid)', hoverinfo='skip'))

    # ---- OCC layers (world frame) ----
    # state x evidence coloring: the g4-vs-g6 difference lives in the evidence
    # dimension (declared=2 vs sensor=1); state alone renders identically.
    sel_free_sensor = (state == 1) & (evid == 1)
    sel_free_declared = (state == 1) & (evid == 2)
    sel_unknown = state == 0
    sel_occ = state == 2
    for sel, color, name, size, opa in (
            (sel_free_sensor, AQUA, 'free MEASURED by sensor', 1.8, 0.8),
            (sel_free_declared, '#8899aa', 'free DECLARED (assumption, not measurement)', 1.8, 0.45),
            (sel_unknown, CRIT, 'unknown (blocked)', 2.0, 0.75),
            (sel_occ, '#7a1212', 'occupied (measured)', 2.8, 0.95)):
        if not sel.any():
            continue
        fig.add_trace(go.Scatter3d(x=pw[sel, 0], y=pw[sel, 1], z=pw[sel, 2], mode='markers',
                                   marker=dict(size=size, color=color), opacity=opa,
                                   name=f'{name} ({int(sel.sum())})'))

    # ---- view poses from joint_states (robot FK top: camera + link5) ----
    try:
        bag = sorted((run / 'sensor_window').glob('sensor_window_0.db3'))[0]
        con = sqlite3.connect(bag)
        tids = {r[0]: r[1] for r in con.execute('select name,id from topics')}
        rows = con.execute('select data from messages where topic_id=?', (tids['/joint_states'],)).fetchall()
        # quick URDF FK for camera_link
        urdf = run / 'runtime' / 'robot.urdf'
        js = []
        for j in ET.parse(urdf).getroot().findall('joint'):
            o = j.find('origin')
            js.append(dict(name=j.get('name'), parent=j.find('parent').get('link'), child=j.find('child').get('link'),
                           xyz=[float(v) for v in (o.get('xyz', '0 0 0').split() if o is not None else '0 0 0'.split())],
                           rpy=[float(v) for v in (o.get('rpy', '0 0 0').split() if o is not None else '0 0 0'.split())],
                           axis=[float(v) for v in (j.find('axis').get('xyz').split() if j.find('axis') is not None else '0 0 1'.split())],
                           type=j.get('type')))
        by_child = {j['child']: j for j in js}
        path, c = [], 'camera_link'
        while c != 'world':
            path.append(by_child[c]); c = by_child[c]['parent']
        path = list(reversed(path))
        idx = {f'elfin_joint{i+1}': i for i in range(6)}
        cam_pts = []
        for (d,) in rows[::max(1, len(rows)//60)]:
            m = deserialize_message(bytes(d), JointState)
            qi = dict(zip(m.name, m.position))
            try:
                q = [qi[f'elfin_joint{i+1}'] for i in range(6)]
            except KeyError:
                continue
            Rm = np.eye(3); t = np.zeros(3)
            for j in path:
                Rj = Rotation.from_euler('xyz', j['rpy']).as_matrix()
                t = t + Rm @ np.array(j['xyz']); Rm = Rm @ Rj
                if j['type'] in ('revolute', 'continuous'):
                    Rm = Rm @ Rotation.from_rotvec(np.array(j['axis']) * q[idx[j['name']]]).as_matrix()
            cam_pts.append(t)
        cam_pts = np.array(cam_pts)
        fig.add_trace(go.Scatter3d(x=cam_pts[:, 0], y=cam_pts[:, 1], z=cam_pts[:, 2], mode='lines+markers',
                                   line=dict(color=INK, width=4), marker=dict(size=3),
                                   name='camera pose track (archived)'))
    except Exception as e:
        print('view track skipped:', e)

    fig.update_layout(
        title='OCC view (world-anchored): ULD solid + ground grid + occupancy cells inside the container interior',
        scene=dict(xaxis_title='world x [m]', yaxis_title='world y [m]', zaxis_title='world z [m]',
                   aspectmode='data'),
        width=1500, height=1000, legend=dict(font=dict(size=12)))
    fig.write_html(args.out, include_plotlyjs='cdn')
    print('wrote', args.out)

if __name__ == '__main__':
    main()
