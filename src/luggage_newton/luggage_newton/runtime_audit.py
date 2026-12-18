"""Count scene construction and offline geometry calls in the isolated Python 3.12 worker."""
from contextlib import contextmanager
import json
import sys


WATCH = {
    ("drop_newton.py", "scene"): "models",
    ("drop_newton.py", "mesh"): "meshes",
    ("drop_newton.py", "build_solver"): "solvers",
    ("seam_check.py", "pairs"): "intersections",
    ("uld_assembly.py", "export"): "exports",
    ("uld_repair.py", "export_part"): "exports",
}


@contextmanager
def observe(folder, epoch):
    monitor = sys.monitoring
    tool = monitor.PROFILER_ID
    counts = dict.fromkeys(WATCH.values(), 0)

    def count(code, offset):
        key = WATCH.get((code.co_filename.rsplit("/", 1)[-1], code.co_name))
        if key is None:
            return monitor.DISABLE
        counts[key] += 1
        if key in ("intersections", "exports"):
            raise RuntimeError("offline geometry in live simulation")

    monitor.use_tool_id(tool, "Newton asset audit")
    try:
        monitor.register_callback(tool, monitor.events.PY_START, count)
        monitor.set_events(tool, monitor.events.PY_START)
        yield
    finally:
        monitor.set_events(tool, 0)
        monitor.register_callback(tool, monitor.events.PY_START, None)
        monitor.free_tool_id(tool)
        with (folder/"runtime_counts.json").open("x") as output:
            json.dump(dict(epoch=epoch, **counts), output)


def check_counts(folder, hello, arrivals):
    counts = json.loads((folder/"runtime_counts.json").read_bytes())
    models = 1 + int("pickup_loaded" in hello)
    meshes = len(hello["loaded"]) + len(hello.get("pickup_loaded", {}))
    # A staged sequential scene spawns parked bodies without new solvers; the
    # disjoint pickup fixture builds one fresh solver per spawn beyond the first.
    staged = hello.get("bodies")
    extra = max(0, arrivals - (staged if staged is not None else 1))
    expected = dict(epoch=hello["epoch"], models=models, meshes=meshes,
                    solvers=models + extra, intersections=0, exports=0)
    if counts != expected or any(type(v) is not int for v in counts.values()):
        raise ValueError(f"unexpected runtime asset calls {counts}, expected {expected}")
    return counts
