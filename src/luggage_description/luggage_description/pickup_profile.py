"""One ROS-free pickup policy for observation, directed queries and Prepare."""
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path

import yaml

from .runtime_profile import StrictLoader, canonical_hash, resolve_profile
from .suction_contact_model import (
    EffectiveContactModel, effective_model, read_device,
)

_DYNAMIC = dict(max_normal_tilt_deg=20., max_normal_deviation_p95_deg=15.,
                min_connected_plane_fraction=.70)


def _limit_m(mm):
    if mm is None:
        return None
    if type(mm) not in (float, int) or not 0 < mm <= 300 or not math.isfinite(mm) or mm / 1000 <= 0:
        raise ValueError("max_peak_to_valley_mm must be null or a positive length within 300 mm")
    return mm / 1000.


@dataclass(frozen=True)
class PreviewSuction:
    max_peak_to_valley_m: float | None
    measured_foam: bool = False

    @classmethod
    def parse(cls, raw):
        try:
            data = yaml.load(raw, Loader=StrictLoader)
        except yaml.YAMLError as error:
            raise ValueError(f"Invalid preview suction config: {error}") from error
        if (not isinstance(data, dict) or "max_peak_to_valley_mm" not in data
                or set(data) - {"max_peak_to_valley_mm", "measured_foam"}):
            raise ValueError("Invalid preview suction config")
        foam = data.get("measured_foam", False)
        if type(foam) is not bool:
            raise ValueError("measured_foam must be boolean")
        return cls(_limit_m(data["max_peak_to_valley_mm"]), foam)

    @classmethod
    def load(cls, path):
        return cls.parse(Path(path).read_bytes())


@dataclass(frozen=True)
class PickupProfile:
    model: EffectiveContactModel
    scene: str
    source: str
    source_sha256: str
    suction_file: str
    suction_sha256: str
    overrides: tuple
    camera: object = None

    @property
    def camera_sha256(self):
        return self.camera.profile_sha256 if self.camera else ""

    @property
    def perception_sha256(self):
        return canonical_hash(dict(contact=self.model.identity_hash, camera=self.camera_sha256))

    def as_dict(self):
        return dict(scene=self.scene, source=self.source, source_sha256=self.source_sha256,
                    suction_file=self.suction_file, suction_sha256=self.suction_sha256,
                    overrides=dict(self.overrides), values=self.model.as_dict(),
                    contact_model_hash=self.model.identity_hash, camera_sha256=self.camera_sha256,
                    perception_sha256=self.perception_sha256)


def resolve_pickup_profile(model_path="", *, scene="dynamic", environment="hardware",
                           suction_file="", overrides=None, camera_file="", camera_sha256="",
                           expected_contact_hash=""):
    """Apply allowlisted CLI > explicit scene > device. No TF or control outputs.

    g4 preserves the previous local preview with its peak limit alone.
    g10 explicitly selects the measured policy, independently of camera or ROI.
    """
    if environment not in ("hardware", "sim", "replay") or scene not in ("strict", "dynamic", "g4", "g10"):
        raise ValueError("INVALID_PICKUP_PROFILE")
    if not model_path:
        from ._share import description_config_path
        model_path = description_config_path("suction_contact_model.yaml")
    values, source_sha256 = read_device(model_path)
    if scene != "strict":
        values = resolve_profile(values, _DYNAMIC, {})
    camera = None
    if camera_file or camera_sha256:
        if environment == "sim" or scene != "g10" or not camera_file or not camera_sha256:
            raise ValueError("INVALID_PICKUP_CAMERA_PROFILE")
        from .sensor_extrinsics import load_preview
        camera = load_preview(camera_file, camera_sha256)

    overrides = {} if overrides is None else overrides
    if not isinstance(overrides, dict) or set(overrides) - {"max_peak_to_valley_mm"}:
        raise ValueError("FORBIDDEN_PICKUP_OVERRIDE")
    policy_sha = ""
    if scene in ("g4", "g10"):
        if not suction_file:
            raise ValueError("EXPLICIT_SUCTION_FILE_REQUIRED")
        raw = Path(suction_file).read_bytes()
        policy_sha = hashlib.sha256(raw).hexdigest()
        policy = PreviewSuction.parse(raw)
        limit = policy.max_peak_to_valley_m
        if overrides:
            limit = _limit_m(overrides["max_peak_to_valley_mm"])
        values.update(max_peak_to_valley_m=limit, measured_foam=scene == "g10" and policy.measured_foam)
    elif suction_file or overrides:
        raise ValueError("EXPLICIT_PREVIEW_SCENE_REQUIRED")
    model = effective_model(values)
    if expected_contact_hash and model.identity_hash != expected_contact_hash:
        raise ValueError("CONTACT_MODEL_HASH_MISMATCH")
    return PickupProfile(model, scene, str(Path(model_path).resolve()), source_sha256,
                         str(Path(suction_file).resolve()) if suction_file else "", policy_sha,
                         tuple(overrides.items()), camera)


def pickup_parameters(profile):
    """Pin both ROS consumers to the policy resolved before node startup."""
    override = ""
    if profile.overrides:
        value = dict(profile.overrides)["max_peak_to_valley_mm"]
        override = "record" if value is None else f"{value}mm"
    return dict(pickup_policy=profile.scene, pickup_peak=override, suction_contact_model_config=profile.source,
                preview_suction_file=profile.suction_file, pickup_contact_hash=profile.model.identity_hash)


def peak_override(text):
    if not text:
        return {}
    if text == "record":
        return {"max_peak_to_valley_mm": None}
    if not isinstance(text, str) or not text.endswith("mm"):
        raise ValueError("pickup_peak requires a millimetre suffix, e.g. 6mm, or record")
    return {"max_peak_to_valley_mm": float(text[:-2])}


def launch_pickup(config, *, environment="hardware", camera=False):
    """Extract only pickup settings from the resolved launch context."""
    return resolve_pickup_profile(
        config.get("suction_contact_model_config", ""), scene=config.get("pickup_policy", "dynamic"),
        environment=environment, suction_file=config.get("preview_suction_file", ""),
        expected_contact_hash=config.get("pickup_contact_hash", ""),
        overrides=peak_override(config.get("pickup_peak", "")),
        camera_file=config.get("preview_profile_file", "") if camera or environment == "sim" else "",
        camera_sha256=config.get("preview_profile_sha256", "") if camera or environment == "sim" else "")


def node_pickup(node, *, detector=False):
    """Standalone detector and Prepare default to the original dynamic gates."""
    def param(name, default=""):
        return node.declare_parameter(name, default).value

    config = dict(suction_contact_model_config=param("suction_contact_model_config"),
                  pickup_policy=param("pickup_policy", "dynamic"), pickup_peak=param("pickup_peak"),
                  preview_suction_file=param("preview_suction_file"),
                  pickup_contact_hash=param("pickup_contact_hash"))
    if detector:
        config.update(preview_profile_file=param("preview_profile_file"),
                      preview_profile_sha256=param("preview_profile_sha256"))
    environment = "sim" if node.get_parameter("use_sim_time").value else "hardware"
    profile = launch_pickup(config, environment=environment, camera=detector)
    node.get_logger().info("pickup_profile " + json.dumps(profile.as_dict(), sort_keys=True))
    return profile
