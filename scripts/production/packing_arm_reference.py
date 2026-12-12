#!/usr/bin/python3
"""Freeze an existing production operation and its scene for offline N6 replay."""

import argparse
from hashlib import sha256
import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from luggage_description.stl_geometry import stl_arrays_from_bytes
from luggage_description.container_geometry import descriptor_from_scene_config
from luggage_description.xacro_robot_with_scene_base import expand_and_patch
from luggage_planning.motion.offline_ik import Urdf, _origin_of, default_urdf_xacro


def transform(translation, rotation):
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = translation
    return matrix


def bounds(urdf):
    for link in urdf.root.findall("link"):
        for collision in link.findall("collision"):
            local = transform(*_origin_of(collision))
            mesh = collision.find("geometry/mesh")
            if mesh is None:
                size = [float(v) for v in collision.find("geometry/box").get("size").split()]
                mesh_digest = None
            else:
                package, filename = mesh.attrib["filename"].removeprefix("package://").split("/", 1)
                path = Path(get_package_share_directory(package)) / filename
                raw = path.read_bytes()
                mesh_digest = sha256(raw).hexdigest()
                vertices, _ = stl_arrays_from_bytes(raw, path)
                if not vertices.size or not np.isfinite(vertices).all():
                    raise ValueError("invalid collision mesh: " + filename)
                low, high = vertices.min(axis=0).astype(float), vertices.max(axis=0).astype(float)
                scale = np.array([float(v) for v in mesh.get("scale", "1 1 1").split()])
                size = ((high - low) * scale).tolist()
                local[:3, 3] += local[:3, :3] @ ((low + high) * .5 * scale)
            yield dict(link=link.attrib["name"], size=size, link_from_box=local.tolist(),
                       mesh_sha256=mesh_digest)


def freeze(source, scene_config):
    if source["production_approved"] is False:
        return dict(candidate_id=source["candidate_id"], production_approved=False,
                    plan_digest=None, certificate_id=None, preset_release=source["preset_release"],
                    production_reason=source["reason"])
    plan = dict(source["plan"])
    geometry = descriptor_from_scene_config(yaml.safe_load(Path(scene_config).read_text()))
    if geometry.geometry_hash != plan["identity"]["geometry_hash"]:
        raise ValueError("scene geometry mismatch")
    digest = plan.pop("plan_digest")
    payload = json.dumps(plan, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
    if not digest or sha256(payload).hexdigest() != digest or source["certified_plan_digest"] != digest:
        raise ValueError("production plan digest mismatch")
    result = dict(plan_digest=digest, certificate_id=plan["certificate_id"],
                  candidate_id=plan["candidate_id"], production_approved=source["production_approved"],
                  preset_release=source["preset_release"], identity=plan["identity"])
    xml, (xyz, rpy) = expand_and_patch(default_urdf_xacro(), scene_config, ["fixed_world:=false"])
    urdf = Urdf(xml)
    world_from_base = transform(xyz, Rotation.from_euler("xyz", rpy).as_matrix())
    def base_pose(key):
        pose = plan[key]
        local = transform(pose["translation"], Rotation.from_quat(pose["quaternion_xyzw"]).as_matrix())
        return (np.linalg.inv(world_from_base) @ local).tolist()

    attachment = source["measured_attachment"]
    tool_from_payload = transform(attachment["t_tool_box_translation"],
                                  Rotation.from_quat(attachment["t_tool_box_quaternion_xyzw"]).as_matrix())
    paths = {link.attrib["name"]: urdf.path_to(link.attrib["name"]) for link in urdf.root.findall("link")}
    reference = {}
    for leg in plan["legs"]:
        reference[leg["name"]] = [
            {name: urdf.tcp(knot["positions"], path).tolist() for name, path in paths.items()}
            for knot in leg["knots"]]
    config = Path(get_package_share_directory("elfin_control")) / "config/elfin_controllers_sim.yaml"
    control = yaml.safe_load(config.read_text())["elfin_arm_controller"]["ros__parameters"]
    return dict(**result, urdf_xml=xml, urdf_sha256=sha256(xml.encode()).hexdigest(),
                legs=plan["legs"], reference_fk=reference, link_bounds=list(bounds(urdf)),
                obstacles=source["obstacles"], allowed_contacts=source["allowed_contacts"],
                payload_size=attachment["measured_dimensions_wdh"],
                tool_from_payload=tool_from_payload.tolist(), controller=control,
                controller_sha256=sha256(config.read_bytes()).hexdigest(),
                world_from_base=world_from_base.tolist(),
                base_from_pick_box=base_pose("world_from_pick_box"),
                base_from_settled_box=base_pose("world_from_settled_box"),
                base_from_release_box=base_pose("world_from_place_box"))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--scene", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    case = freeze(json.loads(args.source.read_bytes()), str(args.scene))
    args.out.mkdir(parents=True)
    path = args.out / "arm.json"
    path.write_text(json.dumps(case, allow_nan=False, sort_keys=True))
    print(path)
    return 0 if case["production_approved"] is True else 2


if __name__ == "__main__":
    raise SystemExit(main())
