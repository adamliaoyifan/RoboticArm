"""Bounded readiness predicates; sensor publication precedes controller activation."""
import time


def wait_static_scene(read, required_ids, *, deadline, clock=time.monotonic, pause=time.sleep,
                      admit=None, required_acm_pairs=()):
    """A responsive scene service can still precede static world insertion."""
    required=set(required_ids)
    if not required:raise ValueError('EXPECTED_STATIC_OBJECTS_REQUIRED')
    while clock()<deadline:
        try:
            response=read()
        except TimeoutError:
            response=None
        if response is None:
            pause(min(.2,max(0.,deadline-clock())))
            continue
        scene=response.scene
        populated={obj.id for obj in scene.world.collision_objects
                   if obj.primitives or any(mesh.triangles for mesh in obj.meshes)}
        if not scene.is_diff and required.issubset(populated) and clock()<deadline:
            try:
                if admit is not None:
                    admit(scene)
                if required_acm_pairs:
                    from luggage_planning.motion.planning_scene_client import acm_pair_allowed
                    if not all(acm_pair_allowed(scene.allowed_collision_matrix,a,b)
                               for a,b in required_acm_pairs):
                        raise ValueError('STATIC_STRUCTURE_ACM_NOT_READY')
            except ValueError:
                # Sync may be between remove/add messages. Wait for a complete
                # correct snapshot, bounded by the same readiness deadline.
                pass
            else:
                if clock()<deadline:
                    return response
        pause(min(.2,max(0.,deadline-clock())))
    raise TimeoutError('STATIC_WORLD_GEOMETRY_NOT_READY')


def wait_active_controllers(read, *, deadline, clock=time.monotonic, pause=time.sleep):
    from luggage_sim_runtime.controller_probe import REQUIRED_CONTROLLERS
    required=set(REQUIRED_CONTROLLERS)
    while clock()<deadline:
        try:
            controllers=read()
        except TimeoutError:
            controllers=None
        if controllers is not None and clock()<deadline:
            active={controller.name for controller in controllers.controller if controller.state=='active'}
            if required.issubset(active):return controllers
        pause(min(.2,max(0.,deadline-clock())))
    raise TimeoutError('CONTROLLERS_NOT_ACTIVE_BEFORE_READINESS_DEADLINE')


def wait_observed_detection(detect, read_domain, *, deadline,
                            clock=time.monotonic, pause=time.sleep, after_stamp_ns=None):
    """Wait for measured geometry and its exact live domain, without relaxing either.

    Detection may succeed before support/height is observable after spawning.
    A domain from a later acquisition cannot repair that incomplete detection.
    This bounded diagnostic client retries observation only, never planning.
    """
    if after_stamp_ns is not None and (type(after_stamp_ns) is not int or after_stamp_ns < 0):
        raise ValueError('EXPLICIT_ACQUISITION_LOWER_BOUND_REQUIRED')
    while clock() < deadline:
        # An idle event-driven detector creates its first domain on this call.
        response = detect(max(0., deadline-clock()))
        if response.success and response.luggage:
            eligible = [box for box in response.luggage if (
                box.height_valid and box.top_surface_valid
                and box.height_source == box.HEIGHT_SOURCE_MEASURED_SUPPORT)]
            # Service and domain use different DDS writers. Allow either to arrive first.
            until = min(deadline, clock() + .25)
            while eligible and clock() < until:
                domain = read_domain()
                for detection in eligible:
                    if (domain is None or not domain.valid or domain.box_id != detection.id
                            or domain.header != detection.header):
                        continue
                    candidates = getattr(detection, 'suction_candidates', ())
                    if any((c.instance_id, c.generation) != (domain.instance_id, domain.generation)
                           for c in candidates):
                        continue
                    if after_stamp_ns is not None:
                        stamp = domain.header.stamp
                        if stamp.sec*10**9+stamp.nanosec <= after_stamp_ns:
                            continue
                    return detection, domain
                pause(min(.01, max(0., until-clock())))
        pause(min(.1, max(0., deadline-clock())))
    raise TimeoutError('COMPLETE_MATCHING_OBSERVATION_UNAVAILABLE')
