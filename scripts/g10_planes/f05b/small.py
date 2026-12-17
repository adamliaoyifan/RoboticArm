"""Common path timing for a successful one-column rebuild."""
import json
import resource
import sys
from time import monotonic

import numpy as np
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import deserialize_message
from luggage_planning.placement_prior.snapshot import build_private_snapshot
from luggage_planning.placement_prior.contracts import Transform
from test_placement_prior_volume import fixture
from luggage_planning.placement_prior.surface import ConfirmedSurface

surface, volume = fixture()
record = surface.record()
record.update(surface_z_container=[[None]], frame_id='container_link')
surface = ConfirmedSurface(json.dumps(record).encode(), b'cdr', surface.confirmation_json)
world = Transform((0., 0., 0.), (0., 0., 0., 1.))
scene = PlanningScene()
times = []
for i in range(31):
    start = monotonic()
    result = build_private_snapshot(surface, scene, 'model', world, volume=volume, collision_margin_m=0.)
    times.append(monotonic()-start)
    assert len(deserialize_message(result.scene_cdr, PlanningScene).world.collision_objects) == 2
print(json.dumps(dict(cold=times[0], times=times[1:], p95=np.percentile(times[1:], 95),
                      total=sum(times[1:]), rss=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
                      digest=result.scene_content_hash)))
