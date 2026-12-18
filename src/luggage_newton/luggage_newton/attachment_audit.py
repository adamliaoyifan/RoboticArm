"""Read-only replay of vacuum and ownership transitions on a private cargo ledger."""
from copy import copy
from dataclasses import dataclass
import math

from luggage_msgs.srv import ReleaseSimBox
from luggage_planning.attachment.vacuum_instance_identity import actuator_instance_id
from luggage_planning.deploy.hardware_place_planning import attachment_from_response

from research.newton_scene.continuity import verify_switch
from .entity import Arrival, Phase


@dataclass(frozen=True)
class Contact:
    """Physical panel contact reported for one solver step, independent of the ROS result."""
    step: int
    arrival: Arrival
    frame: str
    sealed: bool


class AttachmentAudit:
    """One pickup attempt. A verified physical seal survives missing post-seal measurements."""

    def __init__(self, cargo, gate, surface):
        self.surface = surface
        self.cargo = copy(cargo)
        self.gate = gate
        self.target = None
        self.last_step = None
        self.measured = None
        self.stopped = False

    @property
    def can_carry(self):
        return (not self.stopped and self.measured is not None
                and self.cargo.phase is Phase.HELD and self.cargo.current == self.target)

    def _check(self, event, before, after, tcp, arrival):
        if (type(before.step) is not int or type(after.step) is not int or before.step < 1
                or (self.last_step is not None and before.step < self.last_step)):
            raise ValueError('stale attachment step')
        roster = {(a.model_name, a.generation) for a in self.cargo.bodies}
        if before.states.keys() != roster:
            raise ValueError('wrong physical roster')
        target = arrival.model_name, arrival.generation
        verify_switch(before, after, target, event, tcp)
        return before.states[target][0]

    def attach(self, request, response, contact, before, after, tcp):
        arrival = Arrival(actuator_instance_id(request), request.generation)
        if (not request.enable or not request.request_id or not request.scene_revision
                or arrival != self.cargo.current or self.cargo.phase is not Phase.PICKUP
                or self.target is not None or self.stopped):
            raise ValueError('invalid attachment request')
        if (not isinstance(contact, Contact) or type(contact.step) is not int
                or contact.step != before.step or contact.arrival != arrival
                or contact.frame != 'suction_contact_frame' or contact.sealed is not True):
            raise ValueError('missing current sealed panel contact')
        centre = self._check('attach', before, after, tcp, arrival)
        q = tcp.orientation_xyzw
        if len(q) != 4 or not math.isclose(math.hypot(*q), 1., abs_tol=1e-6):
            raise ValueError('invalid contact frame rotation')
        size = (.55, .4, .25)
        verdict = self.gate.evaluate(tcp.position_m, q, centre, size, 8., math.hypot(*size)/2)
        if not verdict.ok:
            raise ValueError(verdict.reason)
        quat = before.states[arrival.model_name, arrival.generation][1]
        gap, clearance = self.surface.gaps(centre, quat, tcp)
        if not math.isfinite(clearance) or clearance <= 0:
            raise ValueError('P04 hard collision')
        if not math.isclose(gap, 0., abs_tol=32 * math.ulp(1.)):
            raise ValueError('missing first contact at suction face')
        self.cargo.attach(arrival)
        self.target, self.last_step = arrival, before.step
        measured = attachment_from_response(
            response, request_id=request.request_id, box_id=request.box_id,
            generation=request.generation, scene_revision=request.scene_revision)
        identity = response.measured_grasp.identity
        box = self.cargo.measured
        if (identity.time_basis != 'scene' or identity.length_unit != 'm'
                or identity.contract_version != 2
                or measured.box_wdh != (box.width, box.depth, box.height)):
            raise ValueError('unbound measured attachment')
        self.measured = measured

    def switch(self, event, before, after, tcp, *, release=None):
        was_stopped = self.stopped
        self.stopped = True
        if (self.target is None or self.cargo.current != self.target
                or self.cargo.phase is not Phase.HELD
                or event not in ('release', 'cancel_held', 'drop')
                or (was_stopped and event == 'cancel_held')):
            raise ValueError('invalid held transition')
        self._check(event, before, after, tcp, self.target)
        if event == 'release':
            request, response = release if release is not None else (None, None)
            if (not isinstance(request, ReleaseSimBox.Request)
                    or not isinstance(response, ReleaseSimBox.Response)
                    or response.success is not True
                    or request.model_name != self.target.model_name
                    or request.expected_generation != self.target.generation):
                raise ValueError('missing or stale release receipt')
        elif release is not None:
            raise ValueError('unexpected release receipt')
        self.last_step = before.step
        if event == 'drop':
            self.cargo.phase = Phase.DROPPED
        elif event == 'release':
            self.cargo.release(self.target)
