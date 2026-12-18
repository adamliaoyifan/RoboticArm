"""Run the N01 A mesh fixture one acknowledged step at a time under Python -I."""
from contextlib import nullcontext
from pathlib import Path
import gc
import json
import socket
import sys
import time
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / "src/luggage_newton"), str(ROOT / "research/newton_scene")]
from luggage_newton.inputs import checked, digest, fixture, RELEASE
from luggage_newton.runtime_audit import observe
from luggage_newton.session import Session, receive, send
import entry_backend


def serve(channel, tmp, assets, epoch, ms, acceleration, reference, pickup, cycle, engine, folder):
    started = time.monotonic_ns()
    info, kernels = fixture(assets, ms)
    session = Session("carryon-A", epoch, ms * 1000000)
    platform_sha = None
    if cycle:
        spec, stream = pickup
        platform = folder / "platform.json"
        platform_sha = digest(platform)
        if checked(platform, platform_sha) != spec:
            raise ValueError("worker and sensor platform mismatch")
        if spec["parent_sha256"] != info["candidate_sha256"] or spec["dt"] != info["dt"]:
            raise ValueError("cycle model mismatch")
        info, pickup = spec, None
    sys.path.insert(0, str(Path(__file__).parent))
    if engine != "newton":
        gc.enable()
        from luggage_newton.environment import run_world
        return run_world(engine, channel, session, assets, ms, info, acceleration, platform_sha, drive)
    staged = len(info.get("cargo_shapes") or [0])
    source = entry_backend.stage(tmp, staged, cargo_shapes=info["cargo_shapes"],
                                 common_anchors=info.get("common_anchors", False))
    sys.path.insert(0, str(tmp))
    import newton
    import newton._src.geometry.sdf_contact as kernel
    import newton._src.solvers.kamino._src.integrators.euler as euler
    import warp as wp
    import drop_newton as drop
    from swept_contacts import SweptContacts

    installed = tmp / "newton"
    expected = dict(kernels)
    if staged > 1:
        import candidate_inputs
        expected = candidate_inputs.registered_kernels(
            dict(instances=[f"carryon-{i}" for i in range(staged)],
                 cargo_shapes=info["cargo_shapes"]))
        patch = installed / entry_backend.CONTACTS
        if (digest(patch) if patch.exists() else None) != expected.get("contacts_patch"):
            raise RuntimeError("unverified staged contact anchors")
    if (Path(kernel.__file__) != source
            or Path(euler.__file__) != installed / entry_backend.INTEGRATOR
            or digest(source) != expected["kernel"] or digest(Path(euler.__file__)) != expected["integrator"]
            or newton.__version__ != "1.6.1" or wp.__version__ != "1.17.0"):
        raise RuntimeError("unverified engine or overlay")
    from attachment import Constraint
    from pickup_island import KaminoStepper, PickupIsland
    arm = None
    if acceleration is not None:
        from arm import Arm
        arm = Arm(assets, info["dt"], acceleration)
    info["loaded"] = {}
    with wp.ScopedDevice(info["device"]):
        loading = time.monotonic_ns()
        model, pipeline, triangles = drop.scene(info)
        loaded = time.monotonic_ns()
        if info["loaded"] != info["sha256"] or model.device.name != "NVIDIA GeForce RTX 5090":
            raise RuntimeError("asset or GPU mismatch")
        ccd = SweptContacts(model, info)
        stepper = KaminoStepper(model, pipeline, ccd, info, evidence=reference is not None)
        island = None
        extra = {}
        constraint = None
        if cycle:
            constraint = Constraint(stepper, session, staged, poses=info.get("poses"))
            extra.update(arrival=vars(constraint.arrival), bodies=constraint.bodies,
                         shapes=[vars(s) for s in ccd.shapes],
                         platform_sha256=platform_sha)
        if pickup is not None:
            spec, stream = pickup
            if spec["parent_sha256"] != info["candidate_sha256"] or spec["dt"] != info["dt"]:
                raise ValueError("wrong pickup fixture")
            island = PickupIsland(spec, session, stream)
            shapes = Path(stream.name).with_name("shapes.json")
            with shapes.open("x") as output:
                json.dump(dict(released=[vars(s) for s in ccd.shapes],
                               pickup=[vars(s) for s in island.ccd.shapes]), output)
            extra.update(pickup_loaded=spec["loaded"], shapes_sha256=digest(shapes),
                         platform_sha256=digest(shapes.with_name("platform.json")))
        sweep = time.monotonic_ns()
        gc.collect()
        gc.enable()
        extra["startup_gc_ns"] = time.monotonic_ns() - sweep
        send(channel, dict(session.packet("hello", 0), release=RELEASE,
                           assets_sha256=digest(assets / "manifest.json"),
                           solver=type(stepper.solver).__name__,
                           newton=newton.__version__, warp=wp.__version__, gpu=model.device.name,
                           started_ns=started, load_ns=loaded-loading, ready_ns=time.monotonic_ns(),
                           kernels=expected, loaded=info["loaded"], triangles=triangles,
                           initial=stepper.current.body_q.numpy()[0].tolist(), **extra))
        drive(channel, session, ms, stepper, arm, constraint, island, reference)


def drive(channel, session, ms, stepper, arm, constraint, island=None, reference=None):
    while True:
        request = receive(channel)
        if request == session.packet("stop", session.seq):
            return
        if constraint and request.get("kind") == "switch":
            send(channel, constraint.switch(session, request))
            continue
        if constraint and request.get("kind") == "entity":
            send(channel, constraint.entity(session, request))
            continue
        if island is not None and request.get("kind") == "entity":
            island.respond(request, session, lambda packet: send(channel, packet))
            continue
        session.check(request, "step", session.seq + 1)
        expect_target = bool(arm and session.seq and session.seq * ms % 10 == 0)
        if ("target" in request) != expect_target:
            raise RuntimeError("command and control ticks differ")
        joints = arm.advance(request.get("target")) if arm else {}
        if constraint:
            index = arm.arm.links.index("suction_contact_frame")
            joints["tcp_velocity"] = arm.arm.state.body_qd.numpy()[index].tolist()
            joints["arrival"] = vars(constraint.arrival)
            joints["phase"] = constraint.physical_phase.name
            count = constraint.advance(channel, session, joints)
        elif island is not None and island.active is not None:
            from pickup_island import advance_pair
            count, pickup_count = advance_pair(stepper, island.active, island.stream)
        else:
            count, pickup_count = stepper.advance(), 0
        session.seq += 1
        row = constraint.index if constraint else 0
        pose, twist = stepper.state(row)
        state = dict(session.packet("state", session.seq), contacts=count,
                     pose=pose, twist=twist, **joints)
        if hasattr(stepper, "floor_contacts"):
            state["floor_contacts"] = stepper.floor_contacts
        if constraint is not None and constraint.bodies > 1:
            state["bodies"] = [pose + twist for pose, twist in
                               (stepper.state(i) for i in range(constraint.bodies))]
        if reference is not None:
            from luggage_newton.reference import capture
            import drop_newton as drop
            state["reference_sha256"] = capture(reference, state, stepper.rows,
                                                drop.record_contacts)
        if island is not None:
            island.record(state, session, pickup_count)
        send(channel, state)


if __name__ == "__main__":
    fd, assets, epoch, ms, mode, folder, output, *spec = sys.argv[1:]
    engine = spec.pop(0) if spec and spec[0] in ("mujoco", "isaaclab") else "newton"
    with socket.socket(fileno=int(fd)) as channel, TemporaryDirectory(prefix="kamino-") as tmp:
        with Path(output).open("xb") if output else nullcontext() as reference:
            with Path(output).with_name("pickup.bin").open("xb") if len(spec) == 1 else nullcontext() as stream:
                pickup = (json.loads(spec[0]), stream) if spec else None
                gc.disable()
                try:
                    with observe(Path(folder), int(epoch)) if engine == "newton" else nullcontext():
                        serve(channel, Path(tmp), Path(assets), int(epoch), int(ms),
                              json.loads(mode), reference, pickup, spec[1:] == ["cycle"], engine, Path(folder))
                finally:
                    gc.enable()
