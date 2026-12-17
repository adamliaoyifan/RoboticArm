"""Local session owner. Face confirmation and candidate requests share one evidence deadline."""
from copy import deepcopy
from dataclasses import dataclass
from secrets import token_urlsafe
from threading import RLock, Thread
from time import monotonic_ns
from typing import Callable

from luggage_msgs.msg import StudyFace, StudyResult, StudyView
from luggage_msgs.srv import ConfirmStudyFace, PrepareStudy, SelectStudyFace

from .study_evidence import ObservedBox, Recapture, freeze, prepare_request


@dataclass
class Choice:
    request_id: str
    placement_id: str
    catalog_id: str
    sequence: int
    state: str = 'QUEUED'
    result: StudyResult | None = None


class StudySession:
    """One active operator page. Ports must never wait under the session lock.

    current reads a local observation snapshot (None on loss). submit dispatches
    once, returning a callable that waits for the summary outside the lock.
    The owner calls invalidate on loss, cancel, disconnect, or source reset,
    even if another identical-looking observation has already arrived.
    """

    def __init__(self, current: Callable[[], ObservedBox | None],
                 capture: Callable[[str, int, int], Recapture],
                 submit: Callable[[PrepareStudy.Request], Callable[[], StudyResult]],
                 clock_ns: Callable[[], int], *, timeout_ns: int, steady_ns=monotonic_ns):
        if timeout_ns <= 0:
            raise ValueError('INVALID_TIMEOUT')
        self._current, self._capture, self._submit = current, capture, submit
        self._clock, self._steady, self._timeout = clock_ns, steady_ns, timeout_ns
        self._lock = RLock()
        self._worker = None
        self.invalidate()

    def invalidate(self):
        with self._lock:
            self._view = StudyView(state='WAITING')
            self._box = self._claim = self._result = None
            self._token = ''
            self._choices: dict[str, Choice] = {}
            self._latest = None
            self._historical = False

    def begin(self):
        """Trusted adapter only, after admission of a unique measured box."""
        with self._lock:
            self.invalidate()
            current = self._current()
            if current is not None:
                self._box, faces = freeze(current)
                self._view = StudyView(session_id=token_urlsafe(), version=1,
                                       state='SELECTABLE', evidence=self._box.evidence, faces=faces)
                self._deadline = self._steady() + self._timeout
            return deepcopy(self._view)

    def _guard(self):
        if self._box is None:
            return 'WAITING'
        try:
            observed = self._current()
            if self._steady() >= self._deadline:
                reason = 'EXPIRED'
            elif observed is None:
                reason = 'LOST'
            elif self._box != observed:
                reason = 'EVIDENCE_CHANGED'
            else:
                return ''
        except Exception:
            reason = 'SOURCE_UNAVAILABLE'
        self.invalidate()
        return reason

    def read(self):
        with self._lock:
            self._guard()
            return deepcopy(self._view)

    def _check(self, request):
        reason = self._guard()
        if reason:
            return reason
        if (request.session_id, request.version) != (self._view.session_id, self._view.version):
            return 'STALE_VIEW'
        return ''

    def select(self, request: SelectStudyFace.Request):
        if type(request) is not SelectStudyFace.Request:
            return SelectStudyFace.Response(diagnostic='INVALID_SELECTION')
        with self._lock:
            reason = self._check(request)
            view = self._view
            if not reason and view.state not in ('SELECTABLE', 'SELECTED'):
                reason = 'CLOSED'
            if reason:
                return SelectStudyFace.Response(diagnostic=reason)
            # Even an unsuccessful reselection revokes the old token.
            self._token = ''
            view.selected, view.state = StudyFace(), 'SELECTABLE'
            view.version += 1
            width, height, _ = map(int, view.evidence.grid.shape)
            x, y = request.x, request.y
            if not (0 <= x < width and 0 <= y < height):
                reason = 'OUT_OF_BOUNDS'
            else:
                hits = [f for f in view.faces if self._box.measured[f.face_id][y * width + x]]
                if len(hits) == 1:
                    view.selected, view.state = hits[0], 'SELECTED'
                    self._token = token_urlsafe()
                    reason = 'SELECTED'
                else:
                    reason = 'OVERLAP' if hits else 'UNMEASURED'
            return SelectStudyFace.Response(diagnostic=reason, view=deepcopy(view),
                                            confirmation_id=self._token)

    def confirm(self, request: ConfirmStudyFace.Request):
        reply = ConfirmStudyFace.Response
        if type(request) is not ConfirmStudyFace.Request:
            return reply(diagnostic='INVALID_CONFIRMATION')
        with self._lock:
            reason = self._check(request)
            if reason:
                return reply(diagnostic=reason)
            if self._claim is not None:
                if self._claim != request:
                    return reply(diagnostic='CONFLICT')
                if self._result is None:
                    return reply(diagnostic='IN_PROGRESS')
                return reply(diagnostic='REPLAY', result=deepcopy(self._result))
            if (self._view.state != 'SELECTED' or not request.request_id.strip()
                    or request.confirmation_id != self._token):
                return reply(diagnostic='INVALID_CONFIRMATION')
            confirmed, entered = self._clock(), self._steady()
            evidence = self._view.evidence
            if confirmed < max(evidence.initial_stamp_ns, evidence.start_state_stamp_ns):
                self.invalidate()
                return reply(diagnostic='INVALID_CLOCK')
            claim = self._claim = deepcopy(request)
            self._token, self._view.state = '', 'RECAPTURING'

        failure = 'CAPTURE_FAILED'
        try:
            fresh = deepcopy(self._capture(claim.request_id, confirmed, entered))
            with self._lock:
                if self._claim is not claim:
                    return reply(diagnostic='INVALIDATED')
                try:
                    internal = prepare_request(self._view, claim.request_id, confirmed, fresh)
                except ValueError as exc:
                    self.invalidate()
                    return reply(diagnostic=str(exc))
                reason = self._guard()
                if reason:
                    return reply(diagnostic=reason)
                failure = 'PREPARE_FAILED'
                self._view.state = 'SOLVING'
                wait = self._submit(internal)
            result = wait()
            if not isinstance(result, StudyResult) or not result.diagnostic:
                raise ValueError('INVALID_SUMMARY')
            with self._lock:
                if self._claim is not claim:
                    return reply(diagnostic='INVALIDATED')
                reason = self._guard()
                if reason:
                    return reply(diagnostic=reason)
                self._view.state, self._result = 'REVIEWED', deepcopy(result)
                return reply(diagnostic='COMPLETED', result=deepcopy(self._result))
        except Exception:
            with self._lock:
                if self._claim is not claim:
                    return reply(diagnostic='INVALIDATED')
                self.invalidate()
                return reply(diagnostic=failure)

    def _review(self, view):
        reason = self._check(view)
        if reason or self._view.state != 'REVIEWED':
            raise ValueError(reason or 'NO_REVIEW')

    def reselect(self, view):
        """Revoke all requests and give the next confirmation a new evidence directory."""
        with self._lock:
            self._review(view)
            if self._historical:
                self.invalidate()
                return
            deadline = self._deadline
            self.begin()
            self._deadline = deadline

    def revoke_planning(self):
        with self._lock:
            if self._view.state != 'REVIEWED':
                self.invalidate()
                return
            self._historical = True
            if self._latest and self._latest.state in ('QUEUED', 'PLANNING'):
                self._latest.state = 'SUPERSEDED'

    def historical(self, view):
        with self._lock:
            self._review(view)
            return self._historical

    def choice(self, view, catalog_id, request_id, placement_id=None):
        """Omit placement_id to poll. A duplicate never promotes an older request."""
        with self._lock:
            self._review(view)
            item = self._choices.get(request_id)
            if item:
                if (catalog_id != item.catalog_id or
                        placement_id is not None and placement_id != item.placement_id):
                    raise ValueError('REQUEST_CONFLICT')
                return deepcopy(item)
            if placement_id is None:
                raise ValueError('UNKNOWN_REQUEST')
            if self._historical:
                raise ValueError('OBSERVATION_POSE_CHANGED')
            if request_id == self._claim.request_id:
                raise ValueError('REQUEST_CONFLICT')
            if self._latest:
                self._latest.state = 'SUPERSEDED'
                self._latest.result = None
            item = Choice(request_id, placement_id, catalog_id, len(self._choices)+1)
            self._choices[request_id] = self._latest = item
            if self._worker is None:
                self._worker = Thread(target=self._drain, daemon=True)
                self._worker.start()
            return deepcopy(item)

    def _drain(self):
        # One worker waits for the running call. There is only one pending slot.
        while True:
            with self._lock:
                item = self._latest
                if not item or item.state != 'QUEUED' or self._guard():
                    self._worker = None
                    return
                item.state = 'PLANNING'
                confirmed, entered = self._clock(), self._steady()
            try:
                fresh = self._capture(item.request_id, confirmed, entered)
                with self._lock:
                    if not self._active(item):
                        continue
                    request = prepare_request(self._view, item.request_id, confirmed, fresh,
                                              catalog_id=item.catalog_id, placement_id=item.placement_id)
                    wait = self._submit(request)
                result = wait()
                if not isinstance(result, StudyResult) or not result.diagnostic:
                    raise ValueError('INVALID_SUMMARY')
            except Exception:
                result = StudyResult(diagnostic='CANDIDATE_PREPARE_FAILED')
            with self._lock:
                if self._active(item):
                    item.result = result
                    item.state = ('VERIFIED' if result.diagnostic == 'STUDY_CANDIDATE_VERIFIED'
                                  else 'FAILED')

    def _active(self, item):
        return self._latest is item and not self._historical and not self._guard()
