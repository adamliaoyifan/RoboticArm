"""Explicit non-scored skip controls at the existing action boundary.

These controls request cancellation through the real Execute action. They never
alter robot state, attachment observations, collision scenes or runtime permits.
"""
import threading
import json


class LoadedBoundaryCancellation:
    def __init__(self,record):
        self.record=record;self.lock=threading.Lock()
        self.handle=None;self.reached=False;self.sent=False;self.future=None

    def feedback(self,message):
        with self.lock:
            feedback=message.feedback
            if feedback.stage=='execute_leg' and feedback.next_leg_index==3:
                self.reached=True
            self._request()

    def accepted(self,handle):
        with self.lock:
            self.handle=handle;self._request()

    def _request(self):
        if not self.reached or self.handle is None or self.sent:return
        self.sent=True
        self.record('safe_skip_control_loaded_boundary',json.dumps(dict(
            goal_id=[int(value) for value in self.handle.goal_id.uuid],stage='execute_leg',next_leg_index=3)).encode())
        self.future=self.handle.cancel_goal_async()
        def terminal(future):
            try:self.record('safe_skip_control_cancel_response',future.result())
            except Exception as error:
                self.record('safe_skip_control_cancel_capture_failure',str(error).encode())
        self.future.add_done_callback(terminal)


def require_control_options(control,*,start,safe_skip,box_count,three_box):
    if control and (not start or not safe_skip or box_count!=1 or three_box):
        raise ValueError('SKIP_CONTROL_REQUIRES_EXPLICIT_SINGLE_NON_SCORED_SKIP_RUN')
