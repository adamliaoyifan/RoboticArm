"""Verify S20 readback, link transforms and arm clearance for every physical step."""
import json

import numpy as np

from accept_simulation import require


class ArmReplay:
    def __init__(self, assets, dt_ns):
        from luggage_newton.control import accelerations
        from luggage_newton.inputs import bundle_root
        from luggage_newton.servo import Servo
        from luggage_planning.motion.offline_ik import JOINTS, Urdf
        from research.newton_scene.motion_replay import ArmScene

        self.scene = ArmScene(assets)
        self.dt_ns = dt_ns
        model = Urdf((assets/'fk/scene.urdf').read_text())
        report = json.loads((assets/'fk/report.json').read_bytes())
        initial = report['validation']['poses']['pickup_observe_sim']['values']
        speeds = [float(model.root.find(f"joint[@name='{j}']/limit").get('velocity')) for j in JOINTS]
        limits = np.column_stack((model.joint_limits(), speeds))
        self.servo = Servo(initial, dt_ns / 1e9, limits, np.asarray(accelerations(bundle_root())))
        self.starting = True
        self.initial_feedback = None
        self.model = model
        self.links = []
        for name in sorted(self.scene.names - {'elfin_base_link'}, key=lambda n: len(model.path_to(n))):
            joint = model.path_to(name)[-1]
            edge = model.joints[joint]
            fixed = model.tcp(initial, [joint]) if edge['type'] == 'fixed' else None
            self.links.append((name, edge['parent'], joint, fixed))

    def _feedback(self, row):
        target = row.get('target')
        issued = row['seq'] > 1 and (row['sim_ns'] - self.dt_ns) % 10_000_000 == 0
        require((target is not None) == issued and (not issued or len(target) == 6),
                f"ARM_COMMAND:{row['seq']}")
        if self.starting and issued:
            if target == self.initial_feedback:
                target = self.servo.goal
            elif not np.array_equal(target, self.servo.goal):
                self.starting = False
        q, dq = self.servo.advance(target)
        actual = np.asarray([row['q'], row['dq']])
        require(actual.shape == (2, 6) and np.max(np.abs(actual - [q, dq])) <= 1e-6,
                f"ARM_FEEDBACK:{row['seq']}")
        if self.initial_feedback is None:
            self.initial_feedback = row['q']

    def step(self, row):
        from research.newton_scene.cell_scene import compare_fk

        self._feedback(row)
        expected = {'elfin_base_link': np.eye(4)}
        for name, parent, joint, fixed in self.links:
            local = self.model.tcp(row['q'], [joint]) if fixed is None else fixed
            expected[name] = expected[parent] @ local
        actual = {k: np.asarray(v) for k, v in row['base_fk'].items()}
        require(all(t.shape == (4, 4) and np.array_equal(t[3], [0, 0, 0, 1]) for t in actual.values()),
                f"ARM_TRANSFORM:{row['seq']}")
        compare_fk(expected, actual)
        hit = self.scene.inspect(row)
        require(hit['gap_m'] > 0 and hit == row['clearance'], f"ARM_CLEARANCE:{row['seq']}")
