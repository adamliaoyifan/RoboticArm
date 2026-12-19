"""Exercise installed launch admission without visiting any device actions."""
from copy import deepcopy
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import SetLaunchConfiguration
import pytest
import yaml

from luggage_description.deploy_manifest import (
    DEPLOY_MANIFEST_SCHEMA, profile_files, validate_deploy_manifest,
)
from luggage_planning.deploy import deploy_profile as profiles
from test_hardware_plan_only_launch import launch_module


SRC = Path(__file__).resolve().parents[2]


def installed(package, name):
    return Path(get_package_share_directory(package)) / name


def launch_context(module, pipeline="joint_operation", **overrides):
    ctx = LaunchContext()
    values = dict(planning_pipeline=pipeline, start_planning="true", scene_tf_config="",
                  atlas_runtime_config="", plan_only="auto", frame_runtime="false")
    ctx.launch_configurations.update({**values, **overrides})
    for action in module._profile_defaults(ctx):
        action.execute(ctx)
    return ctx


def admit(module, ctx):
    for action in module._deploy_profile_gate(ctx):
        if isinstance(action, SetLaunchConfiguration):
            action.execute(ctx)
    return ctx.launch_configurations


@pytest.mark.parametrize("site", [True, False])
def test_installed_manifests_and_all_references_equal_source(site):
    profile = profiles.resolve_deploy_profile(site=site)
    manifest = profile["manifest"]
    path = Path(profile["manifest_path"])
    assert path.read_bytes() == (SRC / "luggage_description/config" / path.name).read_bytes()
    module = launch_module()
    robot_param = module._robot_description(profile["scene_tf_path"])["robot_description"]
    robot_xml = robot_param.evaluate(LaunchContext())
    assert robot_xml.encode() == Path(profile["urdf_path"]).read_bytes()
    profiles.verify_launch_model(manifest, robot_xml, module._semantic_srdf()["robot_description_semantic"])
    assert manifest["schema"] == DEPLOY_MANIFEST_SCHEMA
    assert manifest["atlas_enabled"] is (not site)
    assert manifest["payload_envelopes"] == []
    assert len(manifest["atlas"]) == (0 if site else 1)
    refs = list(profile_files(not site).values())
    for entry in manifest["atlas"]:
        assert entry["payload"] is None
        refs.extend((entry[k]["package"], entry[k]["path"]) for k in ("npz", "meta"))
    for package, rel in refs:
        assert installed(package, rel).read_bytes() == (SRC / package / rel).read_bytes()


def test_joint_operation_gate_composes_verified_site_model_and_vacuum(tmp_path, monkeypatch):
    from luggage_planning.deploy import hardware_packing_launch as packing
    module = launch_module()
    ctx = launch_context(module, operation_run_dir=str(tmp_path / "op"),
                         collision_margin_m="0", vertical_collision_margin_m="0")
    values = admit(module, ctx)
    assert values["scene_tf_config"].endswith("/scene_tf_site_20261210.yaml")
    assert "deploy_atlas_npz" not in values
    assert values["plan_only"] == "false"
    monkeypatch.setattr(packing, "Node", lambda **kwargs: kwargs)
    nodes = module._frame_nodes(ctx)
    vacuum = next(n for n in nodes if n["name"] == "vacuum_controller")
    common = vacuum["parameters"][0]
    for node in nodes:
        if node["name"] in ("motion_planner", "joint_operation_prepare", "vacuum_controller"):
            assert node["parameters"][0]["frame_scene_revision"] == values["deploy_scene_revision"]
    assert common["hardware_pickup"] and common["atlas_enabled"] is False
    assert common["frame_scene_revision"] == values["deploy_scene_revision"]
    assert common["scene_tf_config"] == values["scene_tf_config"]
    assert common["atlas_runtime_config"].endswith("atlas_runtime_disabled.yaml")


def test_historical_pair_only_admitted_for_diagnostics():
    module = launch_module()
    ctx = launch_context(module, "isolated_pick", frame_runtime="true", start_scene="true",
                         frame_driver_peer="", frame_calibration_revision="")
    values = admit(module, ctx)
    assert module._frame_runtime_params(ctx)["frame_scene_revision"] == values["deploy_scene_revision"]
    assert values["plan_only"] == "true"
    assert values["deploy_atlas_npz"].endswith("deploy_update/s20_container_collision_aware.npz")
    with pytest.raises(ValueError, match="plan_only"):
        admit(module, launch_context(module, "isolated_pick", plan_only="false"))


@pytest.mark.parametrize("field", ["urdf", "srdf"])
def test_gate_compares_actual_expansion_and_final_semantics(monkeypatch, field):
    from luggage_description import xacro_robot_with_scene_base as xacro
    module = launch_module()
    if field == "urdf":
        expand = xacro.expand_and_patch
        monkeypatch.setattr(xacro, "expand_and_patch",
                            lambda *a, **kw: (expand(*a, **kw)[0] + " ", None))
    else:
        monkeypatch.setattr(module, "_semantic_srdf", lambda: {"robot_description_semantic": "changed"})
    with pytest.raises(ValueError, match="LAUNCH_MODEL_MISMATCH"):
        admit(module, launch_context(module))


def test_missing_site_urdf_refuses_before_includes(monkeypatch, tmp_path):
    module = launch_module()
    original = profiles.default_resolver()
    missing = profile_files(False)["urdf"]

    def resolve(package, rel):
        return str(tmp_path / "missing") if (package, rel) == missing else original(package, rel)

    monkeypatch.setattr(profiles, "default_resolver", lambda: resolve)
    with pytest.raises(ValueError, match="MANIFEST_FILE_MISSING"):
        admit(module, launch_context(module))


def test_modified_same_named_scene_and_mismatched_profile(tmp_path):
    site = installed(*profile_files(False)["scene"])
    changed = tmp_path / site.name
    changed.write_bytes(site.read_bytes() + b"\n")
    with pytest.raises(ValueError, match="MANIFEST_ASSET_MISMATCH"):
        profiles.resolve_deploy_profile(str(changed), site=True)
    with pytest.raises(ValueError, match="MANIFEST_ASSET_MISMATCH"):
        profiles.resolve_deploy_profile(str(site))
    with pytest.raises(ValueError, match="MANIFEST_ASSET_MISMATCH"):
        profiles.resolve_deploy_profile(atlas_config_arg=str(installed(*profile_files(True)["atlas_config"])),
                                        site=True)


def test_preview_exception_never_ignores_explicit_manifest(tmp_path):
    module = launch_module()
    path = tmp_path / "manifest.yaml"
    path.write_text("schema: invalid\n")
    ctx = launch_context(module, plan_only="true", map_owner="external", operation_search_mode="canonical")
    assert "deploy_manifest" not in admit(module, ctx)
    ctx.launch_configurations["deploy_asset_manifest"] = str(path)
    with pytest.raises(ValueError, match="MANIFEST_SCHEMA_MISMATCH"):
        admit(module, ctx)


@pytest.mark.parametrize("asset", ["manifest", "scene", "urdf", "srdf", "atlas_config"])
def test_drifted_install_rejected_even_if_source_exists(tmp_path, monkeypatch, asset):
    from ament_index_python import packages
    package, rel = (("luggage_description", "config/site_asset_manifest.yaml")
                    if asset == "manifest" else profile_files(False)[asset])
    root = tmp_path / package
    for name in [("luggage_description", "config/site_asset_manifest.yaml"), *profile_files(False).values()]:
        if name[0] == package:
            path = root / name[1]
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(installed(*name).read_bytes())
    (root / rel).write_bytes(b"changed")
    monkeypatch.setattr(packages, "get_package_share_directory",
                        lambda pkg: str(root) if pkg == package else get_package_share_directory(pkg))
    with pytest.raises(ValueError, match="AMBIGUOUS_DEPLOY_ASSET"):
        profiles.resolve_deploy_profile(site=True)


@pytest.mark.parametrize("field", ["joint_names", "tool_transform_identity", "atlas_enabled", "payload"])
def test_no_atlas_does_not_relax_other_identities(field):
    doc = profiles.resolve_deploy_profile(site=True)["manifest"]
    if field == "joint_names":
        doc["urdf"]["joint_names"].reverse()
    elif field == "tool_transform_identity":
        doc["planning"][field]["translation"][0] += .001
    elif field == "payload":
        doc["payload_envelopes"].append([.55, .40, .25])
    else:
        doc[field] = "false"
    with pytest.raises(ValueError):
        validate_deploy_manifest(doc, profiles.default_resolver())


def test_declared_payload_requires_its_own_files():
    doc = profiles.resolve_deploy_profile()["manifest"]
    entry = deepcopy(doc["atlas"][0])
    entry["payload"] = [.55, .40, .25]
    doc["payload_envelopes"].append(entry["payload"])
    entry["basename"] += "_payload_0.55x0.40x0.25"
    for key in ("npz", "meta"):
        path = Path(entry[key]["path"])
        entry[key]["path"] = str(path.parent / (entry["basename"] + path.suffix))
    doc["atlas"].append(entry)
    with pytest.raises(ValueError, match="MANIFEST_FILE_MISSING"):
        validate_deploy_manifest(doc, profiles.default_resolver())


@pytest.mark.parametrize("key", ["npz", "meta"])
def test_diagnostic_pair_sha256_is_mandatory(tmp_path, key):
    doc = profiles.resolve_deploy_profile()["manifest"]
    doc["atlas"][0][key]["sha256"] = "0" * 64
    path = tmp_path / "bad.yaml"
    path.write_text(yaml.safe_dump(doc))
    with pytest.raises(ValueError, match="HASH_MISMATCH"):
        profiles.resolve_deploy_profile(manifest_arg=str(path))


@pytest.mark.parametrize("site", [True, False])
def test_motion_planner_rejects_simulation_fallback_and_ros_redirect(site):
    from luggage_planning.atlas.runtime import DEFAULT_ATLAS_RUNTIME, load_atlas_runtime
    cfg = load_atlas_runtime(str(installed(*profile_files(not site)["atlas_config"])))
    profiles.require_hardware_atlas_config(cfg, site)
    for bad in (DEFAULT_ATLAS_RUNTIME, dict(cfg, atlas_dir="reachability_atlas"),
                dict(cfg, atlas_file="other.npz")):
        with pytest.raises(ValueError, match="INVALID_HARDWARE_ATLAS_CONFIG"):
            profiles.require_hardware_atlas_config(bad, site)
