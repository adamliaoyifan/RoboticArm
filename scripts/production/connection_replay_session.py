"""One explicit original-request lifetime for cold/shared V3 replay.

This owner never renews a deadline between subqueries. Control RPCs and their
actual serialized envelopes are retained separately from original V2 payloads.
"""
import math
import time

from connection_replay_inputs import digest


class ReplaySession:
    def __init__(self, *, service, client, call, retain, directory, backend, seed,
                 direct_check, reuse_graph, records, clock_ns=time.monotonic_ns):
        self.service, self.client, self.call, self.retain = service, client, call, retain
        self.directory, self.backend, self.seed = directory, backend, seed
        self.direct_check, self.reuse_graph = direct_check, reuse_graph
        self.records, self.clock_ns = records, clock_ns
        self.owner = None
        self.completed_owners = set()
        self.generation = 0

    def finish(self):
        if self.owner is None:
            return
        from rclpy.serialization import serialize_message
        index = len(self.records)
        query = self.service.Request(operation='CLOSE',session_id=self.session_id,generation=self.generation)
        self.retain(self.directory/f'control{index:04d}_request.cdr.gz', serialize_message(query))
        record = dict(operation='CLOSE',session_id=self.session_id,generation=self.generation,terminal=False)
        self.records.append(record)
        response, wall = self.call(self.client,query,15.)
        self.retain(self.directory/f'control{index:04d}_response.cdr.gz', serialize_message(response))
        record.update(terminal=True,wall_s=wall,control_success=response.control_success,
                      reason=response.session_reason,retained_bytes=response.retained_bytes)
        if ((response.session_id,response.generation)!=(self.session_id,self.generation)
                or not response.control_success or response.session_reason!='SESSION_CLOSED'
                or response.retained_bytes or response.retained_paths):
            raise RuntimeError('REPLAY_SESSION_CLOSE_UNCONFIRMED')
        self.completed_owners.add(self.owner)
        self.owner = None

    def envelope(self, query, item):
        owner = item.get('owner_request_id')
        budget = item.get('owner_budget_s')
        if owner is None:
            if item.get('derivation',{}).get('kind')!='DERIVED_MOVEGROUP_JOINT_CENTER_BENCHMARK':
                raise ValueError('RECORDED_REQUEST_OWNER_REQUIRED_FOR_SESSION_REPLAY')
            # Identical requested centers may come from separate original
            # MoveGroup attempts. Input equality is not ownership equality:
            # bind each derived standalone benchmark to its recorded call.
            source=item['derivation'].get('source_goal')
            if not isinstance(source,str) or not source:
                raise ValueError('DERIVED_RETURN_ORIGINAL_CALL_SOURCE_REQUIRED')
            owner='postplace-attempt:'+digest(repr((item['input_identity'],source)).encode())
            budget=query.budget_s
        identity = (item['run'],owner)
        if identity != self.owner:
            self.finish()
            if identity in self.completed_owners:
                raise ValueError('REPLAY_CANNOT_REOPEN_COMPLETED_OWNER')
            if not isinstance(budget,(int,float)) or not math.isfinite(budget) or not 0 < budget <= 1200.:
                raise ValueError('RECORDED_POSITIVE_REQUEST_BUDGET_REQUIRED')
            self.owner = identity
            self.generation = max(self.generation+1,self.clock_ns())
            self.session_id = 'offline:'+digest(repr(identity).encode())
            self.deadline_ns = self.clock_ns()+int(budget*1e9)
            self.records.append(dict(operation='BEGIN_LOCAL',session_id=self.session_id,
                generation=self.generation,original_owner=owner,original_run=item['run'],
                original_budget_s=budget,deadline_monotonic_ns=self.deadline_ns))
        wire = self.service.Request(operation='SOLVE',session_id=self.session_id,generation=self.generation,
            deadline_monotonic_ns=self.deadline_ns,backend=self.backend,random_seed=self.seed,
            direct_check=self.direct_check,reuse_graph=self.reuse_graph,max_session_bytes=64*1024**2,
            sampling_mode='global',guide_stddev_rad=.35)
        for field in query.get_fields_and_field_types():
            setattr(wire,field,getattr(query,field))
        return wire

    def validate(self, response):
        if ((response.session_id,response.generation)!=(self.session_id,self.generation)
                or not response.control_success):
            raise RuntimeError('REPLAY_SESSION_CONTROL_REFUSED:'+response.session_reason)
