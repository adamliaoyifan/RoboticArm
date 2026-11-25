"""Join native call evidence without guessing across reused historical IDs."""


class NativeTimingLedger:
    def __init__(self):
        self.pending = []
        self.events = []
        self.missing = []

    def request(self, kind, row, message):
        self.pending.append((kind, row, message))

    def response(self, kind, row, message):
        matches = [(k, r, m) for k, r, m in self.pending
                   if k == kind and m.request_id == message.request_id
                   and all(getattr(m, field) == getattr(message, field)
                           for field in ('snapshot_id', 'scene_sha256', 'model_sha256')
                           if hasattr(m, field) and hasattr(message, field))]
        if len(matches) != 1:
            self.missing.append('ambiguous or unmatched native response: '+row['file'])
            return
        kind, request, _ = matches[0]
        self.pending.remove(matches[0])
        event = self._event(kind, request, message.request_id)
        event.update(response=row['file'], end_monotonic_ns=row['monotonic_ns'],
                     host_s=(row['monotonic_ns']-request['monotonic_ns'])/1e9)
        for field in ('reason', 'elapsed_s', 'success', 'complete', 'all_valid', 'detail'):
            if hasattr(message, field):event[field] = getattr(message, field)
        if hasattr(message, 'diagnostics_json'):
            import json
            event['diagnostics'] = json.loads(message.diagnostics_json or '{}')
        self.events.append(event)

    @staticmethod
    def _event(kind, request, identity):
        return dict(kind=kind, request_id=identity, request=request['file'],
                    response=None, start_monotonic_ns=request['monotonic_ns'])

    def terminal(self, kind, row, value):
        key = (kind, value['request_id'])
        matches = [e for e in self.events if (e['kind'], e['request_id']) == key]
        pending = [p for p in self.pending if (p[0], p[2].request_id) == key]
        if not value['response_received'] and len(pending) == 1 and not matches:
            _, request, message = pending[0]
            self.pending.remove(pending[0])
            event = self._event(kind, request, message.request_id)
            event.update(outcome='caller_stopped', native_completion='not_evaluated')
            self.events.append(event);matches = [event]
        if len(matches) != 1 or pending and value['response_received']:
            self.missing.append('ambiguous or unmatched native terminal: '+row['file'])
            return
        event = matches[0]
        start, end = value['start_monotonic_ns'], value['end_monotonic_ns']
        if end < start:raise ValueError('reversed native caller interval')
        event.update(caller_terminal=row['file'], caller_reason=value['reason'],
                     caller_host_s=(end-start)/1e9, caller_end_monotonic_ns=end)

    def finish(self):
        for kind, row, message in self.pending:
            event = self._event(kind, row, message.request_id)
            event.update(outcome='not_evaluated')
            self.events.append(event)
            self.missing.append('native response and caller terminal missing: '+row['file'])
        return self.events, self.missing
