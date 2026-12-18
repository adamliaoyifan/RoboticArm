"""Optional exact-input pin at the already joined pickup selection boundary.

The existing read-only view service owns exact lookup and diagnostic pinning.
This adapter does not retain observations, choose frames or authorize motion.
"""
import json
import time


class SelectedSuctionCapture:
    def __init__(self, node, *, enabled, call, record):
        self.client = None
        self.call, self.record = call, record
        if enabled:
            from luggage_msgs.srv import GetPickupViewEvidenceV2
            self.request_type = GetPickupViewEvidenceV2.Request
            self.client = node.create_client(GetPickupViewEvidenceV2, '/luggage/get_pickup_view_evidence_v2')

    def capture(self, detection, domain, *, deadline):
        if self.client is None:
            return
        receipt = dict(instance_id=domain.instance_id, generation=int(domain.generation),
            stamp_ns=int(domain.header.stamp.sec)*10**9+int(domain.header.stamp.nanosec),
            domain_sha256=domain.domain_sha256, scope='diagnostic exact selected input; no permission')
        try:
            remaining = deadline-time.monotonic()
            if remaining <= 0:
                raise TimeoutError('SELECTED_INPUT_CAPTURE_DEADLINE')
            request = self.request_type(domain_sha256=domain.domain_sha256,
                detection=detection, generation=domain.generation)
            response = self.call(self.client, request, 'selected_suction_input',
                                 timeout=remaining, deadline=deadline)
            receipt.update(read_success=response.success, reason=response.reason)
        except Exception as error:
            # Capture failure must stay visible without changing measured data,
            # falling back to latest, or hiding the subsequent product refusal.
            receipt.update(read_success=False, reason=type(error).__name__+':'+str(error))
        self.record('selected_suction_input_receipt.json', json.dumps(receipt, sort_keys=True).encode())
