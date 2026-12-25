"""Offline startup timing, service availability and ST09 scene checks."""
from __future__ import annotations

import time
from dataclasses import dataclass, field

DEFAULT_STAGE_DEADLINE = {
    "robot_description": 30.0,
    "controller_manager": 40.0,
    "controllers_active": 40.0,
    "joint_states": 20.0,
}
STAGES = tuple(DEFAULT_STAGE_DEADLINE)

STAGE_TIMEOUT_REASON = {
    "robot_description": "robot_state_publisher_get_parameters_timeout",
    "controller_manager": "controller_manager_service_absent",
    "controllers_active": "controllers_not_active",
    "joint_states": "joint_states_absent_after_controller_startup",
}


def wait_for_service(available, timeout_sec, poll_sec=0.25,
                     clock=time.monotonic, sleep=time.sleep):
    """Poll an existing service client using a single monotonic deadline."""
    deadline = clock() + float(timeout_sec)
    while clock() < deadline:
        if available():
            return True
        sleep(poll_sec)
    return bool(available())


@dataclass
class StageRecord:
    stage: str
    ok: bool
    t_enter: float
    t_exit: float
    detail: dict = field(default_factory=dict)

    @property
    def duration_sec(self) -> float:
        return self.t_exit - self.t_enter

    def as_dict(self) -> dict:
        return {
            "stage": self.stage,
            "ok": self.ok,
            "t_enter_sec": round(self.t_enter, 4),
            "t_exit_sec": round(self.t_exit, 4),
            "duration_sec": round(self.duration_sec, 4),
            "detail": self.detail,
        }


@dataclass
class ProbeResult:
    ok: bool
    reason: str
    stages: list = field(default_factory=list)
    elapsed_sec: float = 0.0

    def as_dict(self) -> dict:
        return {
            "ok": self.ok,
            "reason": self.reason,
            "elapsed_sec": round(self.elapsed_sec, 4),
            "stages": [s.as_dict() for s in self.stages],
            "stage_durations_sec": {
                s.stage: round(s.duration_sec, 4) for s in self.stages
            },
            "last_stage": self.stages[-1].stage if self.stages else None,
        }


def run_stages(checks, deadlines, clock=time.monotonic, poll_sec=0.2,
               global_deadline_sec=None, abort=None):
    """Drive ``STAGES`` in order against ``checks`` under one clock.

    ``checks`` maps a stage name to a callable returning either ``True`` /
    ``False`` or ``(ok, detail_dict)``. Each stage's deadline is measured from
    the moment its predecessor completed, so a slow-but-successful earlier
    stage can never make a later stage look late.

    ``abort`` is an optional callable returning a reason string to stop early
    (used for a dead launch process).
    """
    t_start = clock()
    stages = []
    t_enter = t_start
    for stage in STAGES:
        check = checks[stage]
        deadline = t_enter + float(deadlines[stage])
        detail = {}
        ok = False
        while True:
            if abort is not None:
                reason = abort()
                if reason:
                    stages.append(StageRecord(stage, False, t_enter - t_start,
                                              clock() - t_start, detail))
                    return ProbeResult(False, reason, stages, clock() - t_start)
            outcome = check()
            if isinstance(outcome, tuple):
                ok, detail = outcome[0], (outcome[1] or {})
            else:
                ok, detail = bool(outcome), {}
            now = clock()
            if ok:
                stages.append(StageRecord(stage, True, t_enter - t_start,
                                          now - t_start, detail))
                t_enter = now
                break
            if global_deadline_sec is not None and \
                    now - t_start >= float(global_deadline_sec):
                stages.append(StageRecord(stage, False, t_enter - t_start,
                                          now - t_start, detail))
                return ProbeResult(False, "startup_global_timeout", stages,
                                   now - t_start)
            if now >= deadline:
                stages.append(StageRecord(stage, False, t_enter - t_start,
                                          now - t_start, detail))
                return ProbeResult(False, STAGE_TIMEOUT_REASON[stage], stages,
                                   now - t_start)
            time.sleep(poll_sec)
    return ProbeResult(True, "ok", stages, clock() - t_start)


def cell_binding(install):
    """Check the pose and capture revisions of an archived ST09 installation."""
    from pathlib import Path
    import yaml
    from luggage_description.runtime_identity import scene_revision_from_path

    observe_pose = "pickup_observe_sim"
    root = Path(install)
    desc = root / "luggage_description/share/luggage_description/config"
    planning = root / "luggage_planning/share/luggage_planning/config"
    scene = desc / "scene_tf_deploy.yaml"
    poses = desc / "robot_poses.sim_deploy.yaml"
    atlas = planning / "atlas_runtime_deploy_sim.yaml"
    for path in (scene, poses, atlas):
        if not path.is_file():
            raise FileNotFoundError(path)
    data = yaml.safe_load(poses.read_text(encoding="utf-8")) or {}
    identity = data.get("identity") or {}
    pose_revision = str(identity.get("scene_revision") or "")
    captures = {
        str(name): str((entry or {}).get("scene_revision_at_capture") or "")
        for name, entry in (data.get("poses") or {}).items()
        if isinstance(entry, dict)
    }
    scene_revision = scene_revision_from_path(scene)
    bound = (pose_revision == scene_revision
             and bool(captures)
             and all(value == scene_revision for value in captures.values())
             and observe_pose in (data.get("poses") or {}))
    return {
        "scene_path": str(scene),
        "pose_path": str(poses),
        "atlas_path": str(atlas),
        "pose_name": observe_pose,
        "scene_file_revision": scene_revision,
        "pose_file_revision": pose_revision,
        "capture_revisions": captures,
        "bound": bound,
    }
