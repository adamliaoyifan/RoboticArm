"""Preflight the installed wheel and the selected CUDA device."""

import importlib.metadata as metadata
import sys


class Rejection(Exception):
    def __init__(self, reason: str, detail: str):
        super().__init__(detail)
        self.reason = reason


def probe(device: str) -> dict:
    if sys.version_info[:2] != (3, 12):
        raise Rejection("version_mismatch", f"Python 3.12 required, found {sys.version}")
    versions = {}
    # Each runtime dependency in the wheel has an exact version pin.
    for requirement in metadata.requires("packing-newton"):
        name, expected = requirement.split("==")
        try:
            actual = metadata.version(name)
        except metadata.PackageNotFoundError as error:
            raise Rejection("missing_package", name) from error
        if actual != expected:
            raise Rejection("version_mismatch", f"{name} needs {expected}, found {actual}")
        versions[name] = actual

    import warp as wp

    wp.config.log_level = wp.LOG_WARNING
    devices = {str(d): d for d in wp.get_cuda_devices()}
    if device not in devices:
        raise Rejection("cuda_unavailable", f"requested {device}, visible {list(devices)}")
    selected = devices[device]
    return {
        "python": sys.version,
        "executable": sys.executable,
        "versions": versions,
        "device": device,
        "gpu": selected.name,
        "architecture": selected.arch,
        "cuda_driver": wp.get_cuda_driver_version(),
    }
