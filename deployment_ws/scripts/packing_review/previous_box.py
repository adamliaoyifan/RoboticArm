"""Bind the next read-only preview to a reviewed plan and new sensor evidence."""
from dataclasses import dataclass
import json
from pathlib import Path
from uuid import UUID

import numpy as np


@dataclass(frozen=True)
class PreviousBox:
    receipt: dict
    top_cells: tuple

    @classmethod
    def load(cls, folder, ports):
        from luggage_description.scene_tf_config_utils import load_scene_tf_config, origin_in_world
        from luggage_planning.deploy.manual_handoff import read_handoff, read_snapshot
        from operator_session import review_record
        from report import verified_plan
        from scipy.spatial.transform import Rotation

        review = json.loads((folder/'reviewed.json').read_bytes())
        request = UUID(hex=review['request_id']).hex
        handoff = folder/request/'handoff'
        receipt = read_handoff(handoff)
        if (review != review_record(receipt, 1) or receipt.get('preview_status') != 'PLAN_READY'
                or 'previous_request_id' in receipt or receipt.get('authorized') is not False
                or receipt.get('profile_sha256') != ports.launch['profile_sha256']
                or receipt['scene_sha256'] != ports.args.scene_sha256
                or receipt['model_sha256'] != ports.launch['model_sha256']):
            raise ValueError('FIRST_BOX_REVIEW_MISMATCH')
        snapshot = read_snapshot(handoff)
        scene = Path(ports.launch['scene_config'])
        plan, _ = verified_plan(handoff, scene, receipt, snapshot)
        position, rpy = origin_in_world(load_scene_tf_config(scene))
        settled = plan.world_from_settled_box
        w, d, h = plan.predicted_attachment.measured_dimensions_wdh
        # Probe the centre and each quadrant of the predicted top. Use points
        # inside the box, half a cell below its face, to avoid edge rounding.
        volume = snapshot.volume
        z = (h - volume.resolution_m) / 2
        probes = [(0, 0, z)] + [(x*w/4, y*d/4, z) for x in (-1, 1) for y in (-1, 1)]
        world = Rotation.from_quat(settled.quaternion_xyzw).apply(probes) + settled.translation
        local = Rotation.from_euler('xyz', rpy).inv().apply(world - position)
        xyz = np.floor((local - volume.origin_container) / volume.resolution_m).astype(int)
        if np.any(xyz < 0) or np.any(xyz >= volume.dimensions_xyz):
            raise ValueError('FIRST_BOX_OUT_OF_MAP')
        cells = tuple(int(i) for i in np.ravel_multi_index(xyz.T[::-1], volume.dimensions_xyz[::-1]))
        if any(volume.states[i] != 1 for i in cells):
            raise ValueError('FIRST_BOX_TARGET_WAS_NOT_FREE')
        return cls(receipt, cells)

    def check_update(self, scan, snapshot, arrival):
        first, current = self.receipt, snapshot.source
        if (scan.owner_id != first['owner_id'] or current.epoch != first['epoch']
                or current.geometry_hash != first['geometry_hash']
                or current.config_digest != first['config_digest']
                or current.map_revision <= first['revision']
                or current.observed_revision <= first['observed_revision']
                or current.last_integrated_stamp_ns <= first['stamp_ns']
                or arrival.opened_ns <= first['pickup_stamp_ns']
                or arrival.instance_id == first['instance_id']):
            raise ValueError('POST_PLACEMENT_UPDATE_REQUIRED')
        volume = snapshot.volume
        if any(volume.states[i] != 2 or volume.evidence_sources[i] != 1 for i in self.top_cells):
            raise ValueError('FIRST_BOX_TOP_NOT_OBSERVED')
