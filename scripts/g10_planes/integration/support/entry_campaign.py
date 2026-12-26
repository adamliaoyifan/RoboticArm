"""Opt-in held campaign. A pickup hypothesis must exist before start certification."""
from dataclasses import dataclass
from functools import partial

from luggage_description.payload_geometry.attachment_geometry import freeze_geometry
from luggage_description.suction_contact_model import load_suction_contact_model
from luggage_planning.planning_contract.payload_envelope import EnvelopeLimits

from .entry_offsets import offset_grid
from .entry_reach import ReachModel
from .held_scene import DESCRIPTION, HeldCase
from .held_trial import prepare_inputs, run_one, save
from .selection import ReleaseScreen


def screened_trial(trial, direction):
    case = trial.case
    model = ReachModel.from_urdf(trial.native.stack.model.urdf)
    screen = ReleaseScreen(model, case.world.world_from_container, case.tcp_from_box)
    try:
        with screen.catalog(trial.empty, case.wdh):
            return trial.run(direction)
    finally:
        # A measured plate uses its independent S1 catalog, not the sliding grid.
        save(trial.folder/'screen.json', screen.records)


@dataclass(frozen=True)
class PrePickCase(HeldCase):
    """One independent controlled start. No transition from a bound HeldCase."""
    w_mm: int

    def __post_init__(self):
        contact = load_suction_contact_model(DESCRIPTION/'config/suction_contact_model.yaml')
        if (self.name != 'carryon' or self.w_mm not in (-20,20)
                or not any(abs(w-self.w_mm/1000) < 1e-10 and d == 0
                           for w,d in offset_grid(self.wdh, contact))):
            raise ValueError('INVALID_PRE_PICK_CASE')

    @property
    def geometry(self):
        return freeze_geometry(self.wdh, (-self.w_mm/1000,0.,self.wdh[2]/2), (1.,0.,0.,0.),
                               EnvelopeLimits(0.,(0.,0.,0.),(0.,0.),0.))


def run_offset(native, w_mm):
    initial, cases = prepare_inputs(native, ['carryon'], case_factory=partial(PrePickCase, w_mm=w_mm))
    direction = ('WDH', 0 if w_mm < 0 else 180)
    row = run_one(native, initial, cases['carryon'], direction, 'offset')
    save(native.stack.directory/'pre-pick.json', dict(scope='controlled_pre_pick', w_mm=w_mm,
            execution_permit=False, outcome=row))
    return row
