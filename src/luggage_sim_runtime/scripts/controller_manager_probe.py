#!/usr/bin/env python3
"""Bounded watchdog for the controller_manager (both simulation backends).

The gz_ros2_control plugin fetched the model URDF with one non-retrying
parameter call; when that call is lost the launch stays superficially alive
while nothing will ever happen. This watchdog makes the hang fast and named.
It writes the actual request/response artifacts and a run-scoped receipt under
``ELFIN_STARTUP_EVIDENCE_DIR`` (``<dir>/controller_manager``), which the
startup admission gate and the shared operation driver verify before any
readiness or motion. Exits 0 only after an actual ``ListControllers`` response.

The global graph also includes client-only service names, so advertisement is
not readiness. One persistent node; no ``ros2`` CLI subprocess, because
per-poll node construction adds discovery churn to the very window the plugin
is racing in.
"""
from luggage_sim_runtime.controller_probe import main

if __name__ == "__main__":
    raise SystemExit(main())
