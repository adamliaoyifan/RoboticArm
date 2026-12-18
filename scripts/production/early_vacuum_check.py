"""Replay the production attachment gate at a recorded moving 5 ms state."""
import argparse
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from ament_index_python.packages import get_package_share_directory

from luggage_description.suction_contact_model import load_suction_contact_model
from luggage_newton.vacuum import Arrival, ContactSurface, Vacuum, VacuumGate


def check(world, assets):
    model = Path(get_package_share_directory('luggage_description'))/'config/suction_contact_model.yaml'
    frames = json.loads((assets/'fk/report.json').read_bytes())['frames']
    actuator = Vacuum.__new__(Vacuum)
    actuator.base = np.linalg.inv(frames['container_link']) @ frames['elfin_base_link']
    actuator.gate = VacuumGate()
    actuator.surface = ContactSurface.load(assets, 5, load_suction_contact_model(model))
    actuator.planning_scene = None
    actuator.measurement = SimpleNamespace()
    with (world/"vacuum.jsonl").open() as events:
        request_seq = json.loads(next(events))["seq"]
    class WouldAttach(Exception):
        pass

    def witness(*args, **kwargs):
        raise WouldAttach

    actuator.switch = witness
    with (world/'steps.jsonl').open() as trace:
        for line in trace:
            step = json.loads(line)
            if not request_seq-3000 <= step["seq"] <= request_seq:
                continue
            if step['dt_ns'] != 5000000:
                raise ValueError('expected 5 ms trace')
            if step['phase'] != 'PICKUP' or not step['contacts'] or max(map(abs,step['dq'])) <= 1e-5:
                continue
            actuator.arrival = Arrival(**step['arrival'])
            actuator.event = {}
            actuator.state = step
            context = vars(actuator.arrival)
            ok, reason = actuator.attach(context)
            if ok:
                raise ValueError('accepted while moving')
            actuator.state = dict(step, dq=[0.]*6)
            try:
                actuator.attach(context)
            except WouldAttach:
                return dict(rejected_moving=True,stationary_dispatch=True,dt_ns=step['dt_ns'],seq=step['seq'], dq=step['dq'], reason=reason, **actuator.event)
    raise ValueError('no moving sample with admissible contact')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('world', type=Path)
    parser.add_argument('assets', type=Path)
    args = parser.parse_args()
    print(json.dumps(check(args.world, args.assets)))
