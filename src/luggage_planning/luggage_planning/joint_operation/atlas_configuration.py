"""Read-only atlas preflight shared with the installed operation launch."""
import json
from pathlib import Path

from luggage_planning.joint_operation.atlas import load_operation_atlas
from luggage_planning.joint_operation.atlas_activation import atlas_mode
from luggage_planning.joint_operation.atlas_qualification import raw_model_sha256


def preflight_atlas(files, scene, *, mode, urdf, srdf, scene_revision, world_from_container):
    mode = atlas_mode(mode)
    result = dict(mode=mode, status='ATLAS_DISABLED' if mode=='disabled' else 'ATLAS_UNAVAILABLE_ONLINE_IK',
                  parameters={}, artifact_sha256='', qualified=False)
    if mode=='disabled':
        return result
    try:
        if not files:
            raise ValueError('ATLAS_FILES_UNAVAILABLE')
        folder = Path(files[0]).parent
        receipt = folder/'operation_atlas_qualification_v2.json'
        if not receipt.exists():
            receipt = folder/'operation_atlas_qualification.json'
        result['parameters'] = dict(atlas_npz=files[0], atlas_yaml=files[1],
            atlas_qualification_file=str(receipt), atlas_scene_tf_config=str(scene))
        reader = load_operation_atlas(files[0],files[1],receipt,scene,
            robot_description=urdf,robot_description_semantic=srdf,
            model_sha256=raw_model_sha256(urdf,srdf),scene_revision=scene_revision,
            world_from_container=world_from_container)
        record = json.loads(receipt.read_text())
        result.update(status='ATLAS_QUALIFIED_REQUIRES_CONSUMER_ACTIVATION',qualified=True,
            artifact_sha256=reader.source.artifact_sha256,
            source_model_sha256=record['model_sha256'],runtime_model_sha256=raw_model_sha256(urdf,srdf),
            atlas_model_identity=record.get('atlas_model_identity'))
    except (OSError,TypeError,ValueError,KeyError) as error:
        result['status']='ATLAS_REFUSED_ONLINE_IK:'+type(error).__name__+':'+str(error)
        if mode=='required':
            raise ValueError('ATLAS_REQUIRED_PREFLIGHT_FAILED:'+result['status']) from error
    return result
