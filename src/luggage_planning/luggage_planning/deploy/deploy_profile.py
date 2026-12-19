"""Fail closed on ambiguous, stale or cross-profile hardware assets."""
from pathlib import Path

from luggage_description.deploy_manifest import (
    ATLAS_BASENAME, ATLAS_DIR, DEPLOY_MANIFEST_SCHEMA, DIAGNOSTIC_SCENE, SITE_SCENE, md5_file,
    profile_files, sha256_file, validate_deploy_manifest,
)
from luggage_description.frame_contracts import ContractError
from luggage_description.runtime_identity import sha256_text
from luggage_planning.atlas.model import ReachabilityAtlas
from luggage_planning.atlas.runtime import (
    compute_reachability_scene_hash, verify_atlas_contract,
)

DEPLOY_MANIFEST_BASENAME = "deploy_asset_manifest.yaml"
SITE_MANIFEST_BASENAME = "site_asset_manifest.yaml"
DESCRIPTION_PACKAGE = "luggage_description"


def reject_asset(code, field, expected, received):
    raise ContractError(code, field, expected, received)


def _source_root():
    # Locate the sibling source packages both in a checkout and in its
    # colcon install. A standalone deployment needs only installed shares.
    for parent in Path(__file__).resolve().parents:
        if (parent / "src/luggage_planning/package.xml").is_file():
            return parent / "src"
    return None


def default_resolver(shares=None):
    """Prefer installed bytes, cross-checking the checkout when present."""
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
    source = _source_root()

    def resolve(package, rel):
        if Path(rel).is_absolute() or ".." in Path(rel).parts:
            reject_asset("INVALID_MANIFEST", package, "package-relative path", rel)
        src = source / package / rel if source else None
        try:
            root = (shares or {}).get(package) or get_package_share_directory(package)
        except PackageNotFoundError:
            return str(src) if src else None
        path = Path(root) / rel
        if src and (not src.is_file() or not path.is_file()
                    or src.read_bytes() != path.read_bytes()):
            reject_asset("AMBIGUOUS_DEPLOY_ASSET", rel, str(src), str(path))
        return str(path)

    return resolve


def _file(path, label):
    if not path or not Path(path).is_file():
        reject_asset("DEPLOY_ASSET_MISSING", label, "existing file", path)
    return str(Path(path).absolute())


def require_hardware_atlas_config(config, joint_operation):
    """Reject loader fallback and ROS overrides that select a different cell."""
    if joint_operation:
        valid = (config.get("enabled") is False and not config.get("atlas_dir")
                 and config.get("motion", {}).get("enabled") is False)
    else:
        valid = (config.get("enabled") is True and config.get("hash_policy") == "strict"
                 and config.get("atlas_dir") == ATLAS_DIR.removeprefix("data/")
                 and config.get("basename") == ATLAS_BASENAME)
    if not valid or config.get("atlas_file"):
        reject_asset("INVALID_HARDWARE_ATLAS_CONFIG", "atlas_runtime_config",
                     "disabled" if joint_operation else ATLAS_DIR, config)


def verify_atlas_pair(scene, archived_urdf, npz, meta):
    """Verify sampled dependencies separately from today's launch model."""
    atlas = ReachabilityAtlas.load(npz, meta)
    deps = atlas.meta["dependencies"]
    ok, reason = verify_atlas_contract(
        atlas, md5_file(scene), compute_reachability_scene_hash(scene))
    if (not ok or deps.get("scene_tf_hash") != md5_file(scene)
            or deps.get("urdf_hash") != md5_file(archived_urdf)
            or atlas.meta["payload"].get("enabled") is not False):
        reject_asset("ATLAS_IDENTITY_MISMATCH", "atlas.dependencies",
                     "exact deploy_update empty-load pair", reason or deps)


def verify_launch_model(manifest, robot_xml, semantic_xml):
    for field, expected, actual in (
            ("urdf", manifest["urdf"]["sha256"], sha256_text(robot_xml)),
            ("srdf", manifest["srdf"]["semantic_sha256"], sha256_text(semantic_xml))):
        if expected != actual:
            reject_asset("LAUNCH_MODEL_MISMATCH", field, expected, actual)


def load_profile_manifest(scene, config, manifest_arg, *, site, resolve):
    import yaml
    name = SITE_MANIFEST_BASENAME if site else DEPLOY_MANIFEST_BASENAME
    canonical = resolve(DESCRIPTION_PACKAGE, "config/" + name)
    path = _file(manifest_arg or canonical, "manifest")
    manifest = validate_deploy_manifest(yaml.safe_load(Path(path).read_bytes()), resolve)
    if manifest["schema"] != DEPLOY_MANIFEST_SCHEMA or manifest["atlas_enabled"] != (not site):
        reject_asset("DEPLOY_PROFILE_MISMATCH", "manifest", name, path)
    for key, selected in (("scene", scene), ("atlas_config", config)):
        if manifest[key]["sha256"] != sha256_file(selected):
            reject_asset("MANIFEST_ASSET_MISMATCH", key, manifest[key]["path"], selected)

    return path, manifest


def resolve_deploy_profile(scene_arg="", atlas_config_arg="", manifest_arg="", *,
                           resolver=None, check_atlas=True, site=False):
    """Resolve the site or diagnostic cell before visiting any device include.

    The historical check_atlas switch controls strict planning admission.
    An explicit manifest always requires full admission, even in preview.
    """
    resolve = resolver or default_resolver()
    strict = check_atlas or bool(manifest_arg)
    scene = _file(scene_arg or resolve(DESCRIPTION_PACKAGE, SITE_SCENE if site else DIAGNOSTIC_SCENE),
                  "scene_tf_config")
    config = _file(atlas_config_arg or resolve(*profile_files(not site)["atlas_config"]),
                   "atlas_runtime_config")
    if Path(scene).name in ("scene_tf.yaml", "scene_tf.yaml.example"):
        reject_asset("SIM_SCENE_ON_HARDWARE", "scene_tf_config", "hardware scene", scene)
    if Path(config).name == "atlas_runtime.yaml":
        reject_asset("SIM_ATLAS_ON_HARDWARE", "atlas_runtime_config", "hardware config", config)
    record = dict(scene_tf_path=scene, atlas_runtime_config=config, scene_tf_hash=md5_file(scene))
    if not strict and site:
        # A preview may omit the manifest but cannot redirect atlas loading.
        disabled = _file(resolve(*profile_files(False)["atlas_config"]), "disabled atlas")
        if sha256_file(config) != sha256_file(disabled):
            reject_asset("SIM_ATLAS_ON_HARDWARE", "atlas_runtime_config", disabled, config)
        return record

    path, manifest = load_profile_manifest(scene, config, manifest_arg, site=site, resolve=resolve)

    def asset(entry):
        return resolve(entry["package"], entry["path"])

    record.update(manifest=manifest, manifest_path=path, urdf_path=asset(manifest["urdf"]),
                  urdf_hash=manifest["urdf"]["md5"])
    if not site:
        empty = manifest["atlas"][0]
        npz, meta = asset(empty["npz"]), asset(empty["meta"])
        verify_atlas_pair(scene, asset(manifest["atlas_urdf"]), npz, meta)
        record.update(atlas_npz=npz, atlas_meta=meta)
    return record
