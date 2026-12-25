"""Version 1 policy for a single simulation receipt. No file or ROS access."""
VERSION = 1
CARGO_ENGINES = ('mujoco', 'isaaclab')
STEP_ENGINES = ('newton', *CARGO_ENGINES)
SATURATION_REASON = 'RuntimeError:PREPARE:CPP_DECISION_REFUSED:NO_CERTIFIED_PLAN_IN_BOUNDED_CANDIDATES'

STAGES = ('infrastructure', 'perception', 'planning', 'execution', 'physics',
          'recording', 'audit', 'teardown')
COMMON = ('infrastructure', 'recording', 'audit', 'teardown')
REQUIRED = {
    'ready': COMMON,
    'camera': COMMON + ('perception',),
    'lidar': COMMON + ('perception',),
    'production': STAGES,
    'newton_pickup_truth': STAGES,
    'environment_pickup_truth': COMMON + ('perception', 'planning', 'execution'),
    'mujoco_saturation': STAGES,
    'environment_execution': COMMON + ('perception', 'planning', 'execution'),
    'gazebo_execution': COMMON + ('perception', 'planning', 'execution'),
    'gazebo_declared_size': COMMON + ('perception', 'planning', 'execution'),
    'declared_size': STAGES,
    'diagnostic': COMMON,
}


def mode_of(manifest):
    if manifest.get('until_saturation') is True:
        return 'mujoco_saturation'
    if manifest.get('engine') in STEP_ENGINES:
        sensors = manifest.get('sensors')
        if sensors != 'both':
            return sensors if sensors in ('camera', 'lidar') else 'diagnostic'
    if manifest.get('start_authorized') is False:
        return 'ready'
    if manifest.get('engine') in STEP_ENGINES and manifest.get('size_source') == 'simulation_truth':
        return 'newton_pickup_truth' if manifest['engine'] == 'newton' else 'environment_pickup_truth'
    if manifest.get('engine') in CARGO_ENGINES:
        return 'environment_execution'
    if manifest.get('engine') != 'newton' and manifest.get('outcome') in (
            'ENTRY_SURVEY_COMPLETE', 'SAFE_SKIP_CONTROL_COMPLETE',
            'BOX_SEQUENCE_PROCESSED_WITH_SKIPS', 'BOX_LIMIT_REACHED'):
        return 'diagnostic'
    if manifest.get('engine') != 'newton' and manifest.get('size_source') == 'eval_perfect_geometry':
        return 'gazebo_declared_size'
    if manifest.get('engine') != 'newton' and 'physics_exit_code' not in manifest:
        return 'gazebo_execution'
    return 'production' if manifest.get('size_source', 'measured') == 'measured' else 'declared_size'


def failure(stage, code, detail, evidence='manifest.json'):
    return dict(stage=stage, code=code, detail=detail, evidence=evidence)


def report(manifest, pin, checks, events):
    mode = mode_of(manifest)
    required = REQUIRED[mode]
    stages = {}
    for name in STAGES:
        status = 'UNKNOWN' if name in required else 'NOT_APPLICABLE'
        if events and name in required and (name == 'audit' or 'preflight_exit_code' in manifest
                or (name in ('execution', 'physics') and events[0].get('counts', {}).get('execute_goals') == 0)):
            status = 'NOT_RUN'
        stages[name] = dict(status=status, reason=None, evidence=[], clock_domain=None)
    for stage, facts in checks.items():
        if stage in stages:
            stages[stage].update(status='PASS', evidence=facts['evidence'],
                                 clock_domain=facts.get('clock_domain'))
    events = list(events)
    if not events:
        for name in required:
            if stages[name]['status'] != 'PASS':
                events.append(failure(name, 'EVIDENCE_INCOMPLETE', name))
    for event in reversed(events):
        name = event['stage']
        stage = stages.get(name, stages['infrastructure'])
        code = event['code']
        status = {'CANCELLED': 'CANCELLED', 'NATIVE_REFUSAL': 'REFUSED',
                  'EVIDENCE_INCOMPLETE': 'MISSING', 'REFUSAL_EVIDENCE_INCOMPLETE': 'MISSING',
                  'NEWTON_MISSING_EVIDENCE': 'MISSING', 'CAUSE_UNKNOWN': 'UNKNOWN'}.get(code, 'FAIL')
        stage.update(status=status, reason=code, evidence=[event.get('evidence', 'manifest.json')],
                     clock_domain=event.get('clock_domain'))
    first = events[0] if events else None
    verdict = 'PASS'
    if first:
        verdict = {'NATIVE_REFUSAL': 'REFUSED', 'CANCELLED': 'CANCELLED'}.get(first['code'], 'FAIL')
        if len(events) > 1 and verdict == 'REFUSED':
            verdict = 'FAIL'
    exit_code = {'PASS': 0, 'CANCELLED': 130}.get(verdict, 1)
    if verdict == 'FAIL' and manifest.get('preflight_exit_code') in (2, 75):
        exit_code = manifest['preflight_exit_code']
    return dict(schema_version=VERSION, run_id=manifest.get('run_id'), mode=mode,
                revision=manifest.get('revision'), engine=manifest.get('engine', 'gazebo'),
                config_digest=manifest.get('operation_config_sha256') or manifest.get('profile_sha256'),
                asset_digest=manifest.get('newton_assets_sha256') or manifest.get('release'),
                seal_sha256=pin, raw_outcome=manifest.get('outcome'), stages=stages, checks=checks,
                first_failure=first, secondary_failures=events[1:], verdict=verdict,
                exit_code=exit_code)
