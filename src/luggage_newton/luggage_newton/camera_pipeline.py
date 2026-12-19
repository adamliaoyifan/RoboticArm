"""Run the production event pipeline in its own frozen Python environment."""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import subprocess
import sys

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import yaml

from .entity import Arrival
from .inputs import digest
from .sensors import stop


def camera_command(output, config):
    scene = Path(config['scene_tf_config'])
    from luggage_perception.pickup_parameters import detector_parameters
    from luggage_sim_runtime.operation_launch import operation_perception_parameters
    from luggage_sim_runtime.simulation_pickup_workspace import segmenter_parameters

    package = "luggage_perception"
    share = Path(get_package_share_directory(package))
    script = Path(get_package_prefix(package)) / "lib" / package / "pickup_pipeline_node.py"
    vendor = share / "vendor"
    model = share / "models/yolov8s-world.pt"
    deps = Path(os.environ["LUGGAGE_SEMANTIC_PYDEPS"]).resolve()
    if not (vendor / "clip_pkg").is_dir() or not (vendor / "clip_models").is_dir():
        raise ValueError("missing offline CLIP assets")
    files = [share / "config" / name for name in ("sensor_preprocessor.yaml", "semantic_segmenter.yaml")]
    pins = {str(p): digest(p) for p in [scene, script, *files, model, deps / "DEPLOYED.json"]}
    env = dict(os.environ, YOLO_AUTOUPDATE="false", PYTHONNOUSERSITE="1",
               LUGGAGE_CLIP_VENDOR_DIR=str(vendor), OPENBLAS_NUM_THREADS="1",
               PYTHONPATH=os.pathsep.join([str(deps), os.environ["PYTHONPATH"]]))
    libs = sorted(str(d) for d in deps.glob("nvidia/*/lib"))
    env["LD_LIBRARY_PATH"] = os.pathsep.join([*libs, os.environ.get("LD_LIBRARY_PATH", "")])
    params = segmenter_parameters(str(scene), str(model), config["semantic_require_backend"], config["pickup_mode"])
    params.update({
        "reliable_color_output": True,
        "camera_info_shared": False, "input.color_camera_info": "/camera/color/camera_info",
        "stats_publish_hz": 0.0, "publish_overlay": True, "publish_untracked_cargo": True, "untracked_include_obstacle": True,
        **detector_parameters(scene=str(scene), sim_time=True, semantic=config["use_semantic"] == "true",
                              mode=config["pickup_mode"], top_surface_mode=config["top_surface_mode"],
                              publish_domain=True, cloud_max_age_sec=2.5),
        **operation_perception_parameters(config),
        "eval_declared_size": config["eval_declared_size"] == "true",
        "pickup_evidence_dir": str(output / "pickup"),
    })
    override = output / "camera.yaml"
    override.write_text(yaml.safe_dump({"/**": {"ros__parameters": params}}))
    cmd = [sys.executable, "-u", str(script), "--mirror", "--ros-args"]
    for path in [*files, override]:
        cmd.extend(["--params-file", str(path)])
    return cmd, env, pins


@contextmanager
def open_camera(output, config, arrival):
    identity = Arrival(**arrival)
    cmd, env, pins = camera_command(output, config)
    (output / "camera_inputs.json").write_text(json.dumps(dict(
        arrival=vars(identity), command=cmd, sha256=pins), indent=2))
    with (output / "pickup.log").open("x") as log:
        pipeline = subprocess.Popen(cmd, env=env, stdout=log, stderr=subprocess.STDOUT)
        try:
            yield pipeline
            if pipeline.poll() is not None:
                raise RuntimeError("pickup pipeline stopped")
        finally:
            stop(pipeline)
