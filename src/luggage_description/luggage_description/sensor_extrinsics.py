"""Immutable EOF measurement profiles. No TF publishing."""

from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import re
from xml.etree import ElementTree

import numpy as np
from scipy.spatial.transform import Rotation

from .deploy_manifest import fixed_link_transform
from .runtime_profile import canonical_hash


EOF = "elfin_end_link"
CAMERA = "d555_color_optical_frame"
LIDAR = "livox_frame"
FRAMES = {"camera": CAMERA, "lidar": LIDAR}
DOFS = ["x", "y", "z", "rx", "ry", "rz"]


def _require(ok, field):
    if not ok:
        raise ValueError(f"Invalid EOF profile: {field}")


def _vector(values, size):
    _require(len(values) == size and all(type(x) in (float, int) for x in values),
             "numeric vector")
    a = np.asarray(values, dtype=float)
    _require(np.isfinite(a).all(), "finite vector")
    return a


def _rigid(matrix):
    a = np.asarray(matrix, dtype=float)
    _require(a.shape == (4, 4) and np.isfinite(a).all()
             and np.array_equal(a[3], [0, 0, 0, 1]), "homogeneous transform")
    r = a[:3, :3]
    _require(np.allclose(r.T @ r, np.eye(3), atol=1e-8, rtol=0)
             and np.linalg.det(r) > 0, "proper rotation")
    return a


def _matrix(pose):
    a = np.eye(4)
    a[:3, 3] = _vector(pose["xyz_m"], 3)
    # Both wrist sensors fit inside a one-metre envelope around the flange.
    _require(np.linalg.norm(a[:3, 3]) < 1, "mount distance in metres")
    q = _vector(pose["quaternion_xyzw"], 4)
    _require(abs(np.linalg.norm(q) - 1) <= 1e-6, "unit quaternion")
    a[:3, :3] = Rotation.from_quat(q).as_matrix()
    return a


def _pose(a):
    return dict(xyz_m=a[:3, 3].tolist(),
                quaternion_xyzw=Rotation.from_matrix(a[:3, :3]).as_quat().tolist())


@dataclass(frozen=True)
class Profile:
    """The immutable serialized snapshot owns all state. No reads during projection."""

    _json: str
    source_sha256: str
    profile_sha256: str
    gain: float

    @property
    def model_sha256(self):
        return json.loads(self._json)["validity"]["model_sha256"]

    def camera_correction(self):
        """Local rigid delta after the nominal optical pose. Gain is separate."""
        doc = json.loads(self._json)
        _require(doc["scope"] == "coarse_preview", "preview only")
        nominal = _matrix(doc["validity"]["recorded"]["camera"])
        return _rigid(np.linalg.inv(nominal) @ self.transform("camera"))

    @property
    def intrinsics(self):
        return tuple(json.loads(self._json)["validity"]["K"])

    def transform(self, sensor):
        _require(sensor in FRAMES, "sensor")
        return _matrix(json.loads(self._json)[sensor])

    def project(self, sensor, points_m, base_from_eof, *, frame_id):
        _require(sensor in FRAMES and frame_id == FRAMES[sensor], "input frame")
        points = np.asarray(points_m, dtype=float)
        _require(points.ndim == 2 and points.shape[1] == 3
                 and np.isfinite(points).all(), "valid sensor points")
        if sensor == "camera":
            points = points * self.gain
        a = _rigid(base_from_eof) @ self.transform(sensor)
        return points @ a[:3, :3].T + a[:3, 3]


def _build(validity, *, camera=None, gain=1.0, frozen_dofs=(), report_sha256=None):
    """Rebuild the entire schema on load, including all derived identity fields."""
    _require(set(validity) == {"bag_sha256", "model_sha256", "recorded", "K",
                               "distance", "attitude", "uncertainty"}, "validity")
    for digest in (validity["bag_sha256"], validity["model_sha256"], report_sha256):
        if digest is not None:
            _require(re.fullmatch("[0-9a-f]{64}", digest), "SHA256")
    _require(validity["bag_sha256"] and validity["model_sha256"], "source")
    k = _vector(validity["K"], 9)
    _require(k[0] > 0 and k[4] > 0 and k[8] == 1, "intrinsics")
    _require(type(gain) in (int, float) and np.isfinite(gain) and gain > 0, "gain")
    _require(all(isinstance(x, str) and x for x in frozen_dofs), "frozen_dofs")
    source = canonical_hash(validity)
    scope = "recorded" if camera is None else "coarse_preview"
    doc = dict(schema="luggage.eof/1", scope=scope, source_sha256=source,
               parent_frame=EOF, direction="parent_from_sensor", validity=validity,
               report_sha256=report_sha256,
               depth_model=dict(unit="mm", projection="aligned_pinhole",
                                intrinsics_sha256=canonical_hash(validity["K"]), gain=gain))
    for sensor, frame in FRAMES.items():
        pose = validity["recorded"][sensor]
        _matrix(pose)
        corrected = sensor == "camera" and camera is not None
        if corrected:
            pose = camera
            _matrix(pose)
        _require(set(pose) == {"xyz_m", "quaternion_xyzw"}, "pose")
        doc[sensor] = dict(**pose, frame_id=frame,
                           sensor_id=validity["bag_sha256"] + "/" + frame,
                           source="relative_fit" if corrected else "fixed_chain",
                           frozen_dofs=list(frozen_dofs) if corrected else DOFS)
    doc["profile_id"] = scope + "/" + canonical_hash(doc)
    doc["profile_sha256"] = canonical_hash(doc)
    return Profile(json.dumps(doc, sort_keys=True, indent=2), source,
                   doc["profile_sha256"], gain)


def recorded_profile(xml, camera_link_from_optical, bag_sha256, intrinsics):
    """Default profile from the expanded recording and its optical TF suffix."""
    joints = {j.find("child").get("link"): j
              for j in ElementTree.fromstring(xml).findall("joint")}

    def fixed(link):
        current = link
        seen = set()
        while current != EOF:
            joint = joints.get(current)
            _require(current not in seen and joint is not None
                     and joint.get("type") == "fixed", f"fixed chain to {link}")
            seen.add(current)
            current = joint.find("parent").get("link")
        pose = fixed_link_transform(xml, EOF, link)
        return _matrix(dict(xyz_m=pose["translation"],
                            quaternion_xyzw=pose["quaternion_xyzw"]))

    camera = fixed("camera_link") @ _rigid(camera_link_from_optical)
    return _build(dict(bag_sha256=bag_sha256,
                       model_sha256=hashlib.sha256(xml.encode()).hexdigest(),
                       K=np.asarray(intrinsics).flatten().tolist(),
                       recorded=dict(camera=_pose(camera), lidar=_pose(fixed(LIDAR))),
                       distance="recorded_only", attitude="recorded_only",
                       uncertainty="unmeasured"))


def coarse_preview(base, R, t, gain=1.0, frozen_dofs=(), report_sha256=None):
    """Compose one local camera correction. Keep the recorded LiDAR anchor."""
    doc = json.loads(base._json)
    _require(doc["scope"] == "recorded", "correction already applied")
    _require(np.shape(R) == (3, 3) and np.shape(t) == (3,), "local correction")
    delta = np.eye(4)
    delta[:3, :3], delta[:3, 3] = R, t
    return _build(doc["validity"], camera=_pose(base.transform("camera") @ _rigid(delta)),
                  gain=gain, frozen_dofs=frozen_dofs, report_sha256=report_sha256)


def save_profile(profile, path):
    Path(path).write_text(profile._json + "\n", encoding="utf-8")


def _unique(pairs):
    result = dict(pairs)
    _require(len(result) == len(pairs), "duplicate field")
    return result


def load_profile(path, *, source_sha256):
    """Load strict JSON-form YAML. Pin an independently established source."""
    doc = json.loads(Path(path).read_text(encoding="utf-8"), object_pairs_hook=_unique)
    try:
        options = {}
        if doc["scope"] == "coarse_preview":
            pose = doc["camera"]
            options = dict(camera={key: pose[key] for key in ("xyz_m", "quaternion_xyzw")},
                           gain=doc["depth_model"]["gain"], frozen_dofs=pose["frozen_dofs"],
                           report_sha256=doc["report_sha256"])
        profile = _build(doc["validity"], **options)
        _require(source_sha256 == profile.source_sha256, "source mismatch")
        _require(canonical_hash(doc) == canonical_hash(json.loads(profile._json)),
                 "schema, identity or digest mismatch")
        return profile
    except (TypeError, KeyError, OverflowError) as exc:
        raise ValueError("Malformed EOF profile") from exc


def load_preview(path, expected_sha256):
    """Check the complete candidate against the launcher's pinned identity."""
    source = json.loads(Path(path).read_text(encoding="utf-8"))["source_sha256"]
    profile = load_profile(path, source_sha256=source)
    _require(profile.profile_sha256 == expected_sha256, "preview digest")
    profile.camera_correction()
    return profile
