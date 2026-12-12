"""Closed loop at the stable box boundary. Physics never supplies targets to the policy."""
from dataclasses import asdict, replace
from functools import lru_cache
import hashlib
import json
from pathlib import Path
import select
import subprocess
import time

import numpy as np

from ..physics.actions import Action, Box, Pose, STEPS, ToolSample, load_actions
from ..physics.judge import score
from ..physics.release import ReleaseBatch
from ..physics.verify import save_trace
from ..sensors.render import World, render_world


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, allow_nan=False).encode()).hexdigest()


def perturb(layout, order, seed, ordinal):
    raw = hashlib.sha256(f'{layout}/{order}/{seed}/{ordinal}'.encode()).digest()
    return tuple((v % 11 - 5) / 1000 for v in raw[:2])


def release(layout, hull, old, boxes, xyz, gap):
    x, y, z = xyz
    offset = boxes[-1].dimensions[2]/2
    path = tuple(ToolSample(t, (x, y, z + offset + gap + lift))
                 for t, lift in [(0., .05), (.25, 0.), (.3, 0.)])
    return Action(layout, 'selected', 'stable', hull, boxes, old,
                  Pose(tuple(xyz), (0., 0., 0., 1.)), (0., 0., offset), path, None)


def persist(path, data):
    with path.open('x') as stream:
        json.dump(data, stream, allow_nan=False, sort_keys=True)
    return str(path.resolve())


def scan(path, action, poses, boxes, generation):
    state = np.array([p.vector() for p in poses]).reshape(-1, 7)
    dimensions = np.array([b.dimensions for b in boxes]).reshape(-1, 3)
    world = World(action.layout, np.asarray(action.hull.planes), dimensions, state, state)
    payload = {}
    views = ((1_000_000_000, (.60, -.64, 1.45)), (6_300_000_000, (-.64, -.82, 1.27)),
             (7_300_000_000, (-.48, .46, 1.68)))
    floor_xy_mm = np.mgrid[-695:700:5, -900:685:5].reshape(2, -1).T
    for i, view in enumerate(render_world(world, views=views, floor_xy_mm=floor_xy_mm)):
        payload.update({f't{i}': view.stamp_ns + generation*10_000_000_000,
                        f'o{i}': view.origin_container, f'p{i}': view.points_um,
                        f's{i}': view.structure_terminal})
    np.savez_compressed(path, **payload)
    return hashlib.sha256(path.read_bytes()).hexdigest()


class Task:
    def __init__(self, args):
        self.args = args
        self.root, self.out = args.root.resolve(), args.out.resolve()
        self.out.mkdir(parents=True)
        manifest = self.root/'source/input.json'
        self.actions = load_actions(manifest)
        spec = json.loads(manifest.read_bytes())
        if spec['scene'] != json.loads((self.root/'scene.json').read_bytes()):
            raise ValueError('SCENE_MISMATCH')
        self.bodies = spec['bodies']
        self.count = 0
        self.worlds = {}
        self._batch = lru_cache(maxsize=12)(self._build)
        self.process = subprocess.Popen([
            'scripts/production/run.sh', '/usr/bin/python3', 'scripts/production/packing_episode_reference.py',
            '--serve', '--out', str(self.out), '--root', str(self.root),
            '--position-ranker', args.position_ranker, '--policy-weights', args.policy_weights,
            '--weights-sha256', getattr(args, 'weights_sha256', ''),
            '--manifest-sha256', getattr(args, 'manifest_sha256', '')],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)

        try:
            ready = self._receive()
            if ready['selection']['position_ranker'] != args.position_ranker:
                raise ValueError('UNEXPECTED_RANKER')
            persist(self.out/'ready.json', ready)
        except BaseException:
            self.close()
            raise

    def _receive(self):
        if not select.select([self.process.stdout], [], [], 120)[0]:
            raise TimeoutError('OBSERVER_TIMEOUT')
        line = self.process.stdout.readline()
        if not line:
            raise RuntimeError('OBSERVER_DISCONNECTED')
        result = json.loads(line)
        if 'error' in result:
            raise RuntimeError(result['error'])
        return result

    def _build(self, layout, boxes):
        exemplar = next(a for a in self.actions if a.layout == layout)
        return ReleaseBatch([replace(exemplar, boxes=boxes)])

    def close(self):
        self.process.stdin.close()
        try:
            self.process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
        self.process.stdout.close()
        self._batch.cache_clear()

    def _observe(self, state):
        i = len(state['actions'])
        dimensions = state['queue'][i].dimensions if i < len(state['queue']) else ()
        step = state['folder']/str(i)
        step.mkdir()
        returns = step/'returns.npz'
        sha = scan(returns, state['template'], state['poses'], state['boxes'], i)
        req = dict(returns=str(returns), sha256=sha, dimensions=dimensions, generation=i,
                   after_ns=state.get('stamp_ns', 0), placement_policy=self.args.placement_policy)
        self.process.stdin.write(json.dumps(req) + '\n')
        self.process.stdin.flush()
        result = self._receive()
        result['source'] = str(step)
        if result['view']['scan_sha256'] != sha:
            raise ValueError('WRONG_RETURN_SET')
        view = result['view']
        if view['generation'] != i or view['stamp_ns'] <= state.get('stamp_ns', 0):
            raise ValueError('OBSERVATION_NOT_ADVANCED')
        state.update(stamp_ns=view['stamp_ns'], observation=result)
        persist(step/'observation.json', result)

    def _snapshot(self, state):
        snap = dict(case=state['case'], family_sha256=state['family_sha256'], seed=state['seed'],
                    order=state['order'], actions=state['actions'], holding=False,
                    poses=[pose.vector() for pose in state['poses']], velocities=state['velocities'],
                    view=state['observation']['view'], terminal=state.get('terminal'))
        target = state['folder']/str(len(state['actions']))/'snapshot.json'
        pointer = dict(path=persist(target, snap), sha256=digest(snap))
        persist(target.with_name('restore.json'), pointer)
        state['snapshot'] = pointer
        return pointer

    def reset(self, world, case, seed, order='A'):
        if type(world) is not int or world < 0 or Path(case).name != case or order not in ('A', 'B') or type(seed) is not int:
            raise ValueError('INVALID_RESET')
        families = json.loads((self.root/'families.json').read_bytes())
        if case not in families:
            raise ValueError('UNKNOWN_CASE')
        family = json.loads((self.root/case/'case.json').read_bytes())
        if family != families[case]:
            raise ValueError('FAMILY_MISMATCH')
        template = next(a for a in self.actions if a.layout == family['layout'])
        names = ['inch20', 'carryon', 'inch28']
        if order == 'B':
            names.reverse()
        def body(name):
            row = self.bodies[name]
            return Box(name, tuple(row['dimensions']), row['mass_kg'], row['friction'])
        poses = template.old
        if 'centers_xy_container' in family:
            poses = tuple(replace(pose, center_container=(*xy, pose.center_container[2]))
                          for pose, xy in zip(poses, family['centers_xy_container'], strict=True))
        folder = self.out/f'world-{world}-{self.count}'
        self.count += 1
        folder.mkdir()
        state = dict(template=template, order=order, case=case, family_sha256=digest(family), seed=seed,
                     queue=tuple(map(body, names)), folder=folder, boxes=template.boxes[:-1],
                     poses=poses, actions=[], velocities=[[0.]*6 for _ in poses])
        self.worlds.pop(world, None)
        self._observe(state)
        pointer = self._snapshot(state)
        self.worlds[world] = state
        return dict(window=state['observation']['window'], snapshot=pointer)

    def restore(self, world, snapshot):
        self.worlds.pop(world, None)
        data = json.loads(Path(snapshot['path']).read_bytes())
        if (digest(data) != snapshot['sha256'] or data.get('holding') is not False
                or data.get('terminal') or len(data['velocities']) != len(data['poses'])):
            raise ValueError('INVALID_STABLE_SNAPSHOT')
        self.reset(world, data['case'], data['seed'], data['order'])
        try:
            for item in data['actions']:
                self.step(world, item['id'])
        except Exception:
            self.worlds.pop(world, None)
            raise
        state = self.worlds[world]
        if state['snapshot']['sha256'] != snapshot['sha256']:
            del self.worlds[world]
            raise ValueError('RESTORE_DIVERGED')
        return dict(window=state['observation']['window'], snapshot=state['snapshot'])

    def step(self, world, id):
        state = self.worlds[world]
        obs = state['observation']
        i = len(state['actions'])
        if state.get('terminal') or id not in obs['order']:
            raise ValueError('INVALID_OR_REPEATED_ACTION')
        xyz = obs['window']['features'][obs['window']['ids'].index(id)][:3]
        boxes = state['boxes'] + (state['queue'][i],)
        physics = release(state['template'].layout, state['template'].hull, state['poses'],
                          boxes, xyz, obs['gap'])
        dx, dy = perturb(state['case'], state['order'], state['seed'], i+1)
        action = physics.shifted(dx, dy)
        folder = state['folder']/str(i)
        persist(folder/'action.json', asdict(action))
        state['terminal'] = 'INTERRUPTED'
        started = time.monotonic()
        trace, = self._batch(action.layout, boxes).run([action])
        outcome = score(action, trace)
        persist(folder/'physics.json', dict(trace=save_trace(folder/'trace.npz', action, trace),
                outcome=outcome, elapsed_s=time.monotonic()-started))
        state['actions'].append(dict(id=id, displacement=[dx, dy], outcome=outcome))
        state.update(boxes=boxes, velocities=trace.speeds[-1].tolist(),
                     poses=tuple(Pose(tuple(q[:3].tolist()), tuple(q[3:].tolist())) for q in trace.poses[-1]))
        self._observe(state)
        result = state['observation']
        reason = (outcome['failures'][0] if outcome['failures'] else
                  'COMPLETE' if i+1 == len(state['queue']) else 'NO_POSITION' if not result['order'] else None)
        state['terminal'] = reason
        try:
            pointer = self._snapshot(state)
        except Exception:
            state['terminal'] = 'INTERRUPTED'
            raise
        return dict(window=None if reason else result['window'], reward=1. if outcome['success'] else -1.,
                    terminated=bool(reason), truncated=False, final_observation=result['view'], reason=reason,
                    solver='Newton SolverXPBD', physics_steps=STEPS, snapshot=pointer)
