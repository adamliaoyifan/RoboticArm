"""Compatibility imports for existing empty-arm view consumers."""
from luggage_planning.joint_operation.single_path_certification import (
    ViewMotionCertificate, NativeSinglePathCertificationPort,
)
NativeViewCertificationPort = NativeSinglePathCertificationPort
