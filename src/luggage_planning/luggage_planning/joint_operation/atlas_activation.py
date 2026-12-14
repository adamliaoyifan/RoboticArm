"""Atlas experiment mode and actual preparation-consumer activation boundary."""


MODES = ('required', 'optional', 'disabled')
STATUS_PARAMETER = 'atlas_activation_status'


def require_atlas_disabled(mode):
    if mode != 'disabled':
        raise ValueError('OPERATION_ATLAS_RETIRED')


def atlas_mode(value):
    if value not in MODES:
        raise ValueError('ATLAS_MODE_INVALID:'+str(value))
    return value


def activation_status(mode, reader, router, hints, *, model_sha256, reason):
    """Called after wiring; path/configuration presence is never activation."""
    mode = atlas_mode(mode)
    active = (reader is not None and reader.atlas is not None
              and router.atlas is reader and hints is not None and hints.reader is reader)
    if mode == 'disabled' and active:
        raise ValueError('ATLAS_DISABLED_BUT_ACTIVE')
    if mode == 'required' and not active:
        raise ValueError('ATLAS_REQUIRED_NOT_ACTIVE:'+reason)
    return dict(schema='luggage.operation_atlas_activation/1', mode=mode,
        active=active, runtime_model_sha256=model_sha256,
        artifact_sha256=reader.source.artifact_sha256 if active else '',
        reason='ATLAS_ACTIVE' if active else reason)


def require_activation(status, *, expected_mode, model_sha256, artifact_sha256):
    """Driver gate over the prepare node's read-only, post-wiring status."""
    if (not isinstance(status, dict) or status.get('schema')!='luggage.operation_atlas_activation/1'
            or status.get('mode')!=atlas_mode(expected_mode)
            or status.get('runtime_model_sha256')!=model_sha256):
        raise ValueError('ATLAS_ACTIVATION_IDENTITY_MISMATCH')
    if expected_mode=='required' and (status.get('active') is not True
            or not artifact_sha256 or status.get('artifact_sha256')!=artifact_sha256):
        raise ValueError('ATLAS_REQUIRED_NOT_ACTIVE')
    return status
