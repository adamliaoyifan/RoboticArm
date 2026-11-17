"""Retired fixed-head projection; retain this module as a deployment target.

Payload aperture proposals and native whole-model collision checks own the
current behavior. Projecting every fixed camera/head part into the opening
wrongly requires parts remaining outside the ULD to enter it (27248965).
The module path remains in python_module_layout.json so installation migration
can validate and prune the former flat path without a compatibility re-export.
"""
