"""Strict shared launch resolution and immutable v2 process contracts.

Only package:// references need the ament index. A resolved profile is intent, not proof of running peers.
Consumer admission is implemented separately in runtime_readiness.
"""
from copy import deepcopy
import hashlib
import json
from pathlib import Path

from .frame_contracts import ContractError

PROFILE_SENTINEL = "__profile__"
_FROZEN_BASES = "__frozen_bases__"
IDENTITY_FIELDS = (
    "scene_revision", "calibration_revision", "urdf_sha256", "srdf_sha256",
    "tool_link", "joint_names", "geometry_hash", "atlas_sha256",
    "atlas_certification_sha256", "endpoints",
)


def reject(code, field, expected, received):
    raise ContractError(code, field, expected, received)


def sha256_file(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def canonical_hash(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(",", ":"),
                                     allow_nan=False).encode()).hexdigest()


def flatten_profile(data):
    """Groups organize YAML only; duplicate leaf names are always ambiguous."""
    if not isinstance(data, dict):
        reject("INVALID_PROFILE", "profile", "mapping", data)
    result = {}

    def visit(group):
        for key, value in group.items():
            if not isinstance(key, str) or not key:
                reject("INVALID_PROFILE", "key", "nonempty string", key)
            if isinstance(value, dict):
                visit(value)
            elif key in result:
                reject("DUPLICATE_PROFILE_KEY", key, "one declaration", value)
            else:
                result[key] = value
    visit(data)
    return result


class Profile(dict):
    """Flat launch settings with the origin of inherited leaves."""

    def __init__(self):
        super().__init__()
        self.sources = {}
        # Identify the declaring layer independently of its logical receipt label.
        self.source_files = {}
        self.source_digests = {}


def _profile_path(reference, directory):
    if not reference.startswith("package://"):
        return (directory / reference).resolve()
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
    package, _, relative = reference[len("package://"):].partition("/")
    if not package or not relative or Path(relative).is_absolute() or ".." in Path(relative).parts:
        reject("INVALID_PROFILE_BASE", "extends", "package-relative file", reference)
    try:
        share = get_package_share_directory(package)
    except PackageNotFoundError:
        reject("MISSING_PROFILE", "extends", "installed package", reference)
    return (Path(share) / relative).resolve()


def _profile_layers(path):
    """Yield each declaring file, its logical source, original text and local settings."""
    import yaml

    class UniqueKeys(yaml.SafeLoader):
        def construct_mapping(self, node, deep=False):
            seen = set()
            for key_node, _ in node.value:
                key = self.construct_object(key_node)
                if not isinstance(key, str) or key in seen:
                    reject("DUPLICATE_OR_INVALID_PROFILE_KEY", str(key), "unique string", key)
                seen.add(key)
            return super().construct_mapping(node, deep)

    def layer(file, source, text, data):
        if isinstance(data, dict) and ("extends" in data or _FROZEN_BASES in data):
            reject("INVALID_PROFILE_BASE", _FROZEN_BASES, "self-contained layers", source)
        return file, source, text, flatten_profile({} if data is None else data)

    def visit(reference, directory, ancestors, source):
        if not isinstance(reference, str) or not reference.strip():
            reject("INVALID_PROFILE_BASE", "extends", "nonempty path", reference)
        file = _profile_path(reference, directory)
        if file in ancestors:
            reject("CYCLIC_PROFILE", "extends", "acyclic inheritance", str(file))
        if not file.is_file():
            reject("MISSING_PROFILE", "profile", "existing file", str(file))
        text = file.read_bytes().decode("utf-8")
        data = yaml.load(text, Loader=UniqueKeys)
        if isinstance(data, dict) and "extends" in data:
            if _FROZEN_BASES in data:
                reject("INVALID_PROFILE_BASE", "extends", "one base", reference)
            parent = data.pop("extends")
            yield from visit(parent, file.parent, ancestors | {file}, parent)
        elif isinstance(data, dict) and _FROZEN_BASES in data:
            bases = data.pop(_FROZEN_BASES)
            if not isinstance(bases, list) or not bases:
                reject("INVALID_PROFILE_BASE", _FROZEN_BASES, "nonempty list", bases)
            for base in bases:
                if (not isinstance(base, dict) or set(base) != {"source", "yaml"}
                        or not isinstance(base["source"], str) or not base["source"].strip()
                        or not isinstance(base["yaml"], str)):
                    reject("INVALID_PROFILE_BASE", _FROZEN_BASES, "source and YAML text", base)
                yield layer(file, base["source"], base["yaml"], yaml.load(base["yaml"], Loader=UniqueKeys))
        yield layer(file, source, text, data)

    if path:
        origin = str(path) if str(path).startswith("package://") else "profile"
        yield from visit(str(path), Path.cwd(), set(), origin)


def load_profile(path):
    """Resolve one base per file, from oldest ancestor to most specific profile."""
    result = Profile()
    for file, source, text, settings in _profile_layers(path):
        result.update(settings)
        result.sources.update(dict.fromkeys(settings, source))
        result.source_files.update(dict.fromkeys(settings, file))
        result.source_digests.update(dict.fromkeys(settings, hashlib.sha256(text.encode()).hexdigest()))
    return result


def frozen_profile_bytes(path):
    """Embed ancestors in resolution order. Their references become labels only."""
    import yaml
    *parents, (_, _, original, leaf) = _profile_layers(path)
    if not parents:
        return original.encode()  # Preserve archived workload bytes.
    # Keep the oldest base byte-exact for shared-file identity. Every later
    # layer contributes just its own declarations, without live parent links.
    leaf[_FROZEN_BASES] = [
        dict(source=source, yaml=text if index == 0 else yaml.safe_dump(settings))
        for index, (_, source, text, settings) in enumerate(parents)
    ]
    return yaml.safe_dump(leaf).encode()


def resolve_profile(defaults, profile, overrides):
    """CLI > profile > defaults. Reject unknowns even when CLI masks them."""
    for source, values in (("profile", profile), ("CLI", overrides)):
        unknown = sorted(set(values) - set(defaults))
        if unknown:
            reject("UNKNOWN_PROFILE_SETTING", source, sorted(defaults), unknown)
    resolved = deepcopy(defaults)
    resolved.update(deepcopy(profile))
    resolved.update({key: deepcopy(value) for key, value in overrides.items()
                     if value != PROFILE_SENTINEL})
    return resolved


def launch_text(value):
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, (list, tuple)):
        return ",".join(str(item) for item in value)
    return str(value)


def validate_identity(identity):
    if not isinstance(identity, dict):
        reject("MISSING_IDENTITY", "identity", "mapping", identity)
    if type(identity.get("contract_version")) is not int or identity["contract_version"] != 2:
        reject("CONTRACT_VERSION_MISMATCH", "contract_version", 2, identity.get("contract_version"))
    for key in IDENTITY_FIELDS:
        value = identity.get(key)
        if not value or isinstance(value, str) and not value.strip():
            reject("MISSING_IDENTITY", key, "nonempty identity", value)
        if key not in ("joint_names", "endpoints") and not isinstance(value, str):
            reject("INVALID_IDENTITY", key, "string", value)
        if key.endswith("sha256") and (not isinstance(value, str) or len(value) != 64
                or any(c not in "0123456789abcdef" for c in value)):
            reject("INVALID_IDENTITY_HASH", key, "SHA256 hex", value)
    joints = identity["joint_names"]
    if (not isinstance(joints, list) or any(not isinstance(j, str) or not j.strip() for j in joints)
            or len(set(joints)) != len(joints)):
        reject("JOINT_ORDER_MISMATCH", "joint_names", "unique ordered names", joints)
    endpoints = identity["endpoints"]
    if not isinstance(endpoints, dict):
        reject("ENDPOINT_TYPE_MISMATCH", "endpoints", "endpoint/type mapping", endpoints)
    from .runtime_manifest import validate_endpoint_type
    for name, message_type in endpoints.items():
        validate_endpoint_type(name, message_type)
    return deepcopy(identity)
