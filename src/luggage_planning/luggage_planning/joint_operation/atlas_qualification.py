"""Explicit atlas qualification migration; the runtime never writes receipts."""
from dataclasses import asdict
import hashlib
import json
from pathlib import Path

from luggage_description.atlas_model_identity import (
    atlas_model_identity, verify_source_model_identity,
)
from luggage_planning.atlas.proposals import AtlasProposalReader, AtlasQualification


SCHEMA = 'luggage.operation_atlas_qualification/2'
SOURCE_MODELS = {'urdf': 'robot_description.xml', 'srdf': 'robot_description_semantic.xml'}


def package_resource(package, relative_path):
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory(package))/relative_path


def raw_model_sha256(urdf, srdf):
    return hashlib.sha256((urdf+srdf).encode()).hexdigest()


def source_models(folder, record):
    if record.get('source_models') != SOURCE_MODELS:
        raise ValueError('ATLAS_SOURCE_MODEL_REFERENCES_INVALID')
    return tuple((folder/SOURCE_MODELS[name]).read_text() for name in ('urdf', 'srdf'))


def validate_runtime_model(record, folder, *, urdf, srdf, model_sha256, resolve):
    """Keep v1 byte-strict; v2 adds reviewed reuse, never new execution identity."""
    if 'schema' not in record:
        if set(record) != {'qualification', 'model_sha256', 'scene_revision'} or record['model_sha256'] != model_sha256:
            raise ValueError('atlas reviewed runtime identity mismatch')
        return
    expected = {'schema', 'qualification', 'model_sha256', 'scene_revision',
                'source_models', 'atlas_model_identity', 'migration'}
    if record.get('schema') != SCHEMA or set(record) != expected:
        raise ValueError('ATLAS_QUALIFICATION_SCHEMA_UNSUPPORTED')
    if srdf is None or raw_model_sha256(urdf, srdf) != model_sha256:
        raise ValueError('ATLAS_RUNTIME_RAW_MODEL_MISMATCH')
    original_urdf, original_srdf = source_models(folder, record)
    if raw_model_sha256(original_urdf, original_srdf) != record['model_sha256']:
        raise ValueError('ATLAS_SOURCE_RAW_MODEL_MISMATCH')
    if hashlib.md5(original_urdf.encode()).hexdigest() != record['qualification']['urdf_hash']:
        raise ValueError('ATLAS_SOURCE_URDF_DEPENDENCY_MISMATCH')
    migration = record['migration']
    original_receipt = folder/'operation_atlas_qualification.json'
    if (set(migration) != {'source_receipt_sha256', 'validation_id'} or not migration['validation_id']
            or hashlib.sha256(original_receipt.read_bytes()).hexdigest() != migration['source_receipt_sha256']):
        raise ValueError('ATLAS_MIGRATION_PROVENANCE_MISMATCH')
    old = json.loads(original_receipt.read_text())
    if any(old[key] != record[key] for key in ('qualification', 'model_sha256', 'scene_revision')):
        raise ValueError('ATLAS_SOURCE_QUALIFICATION_CHANGED')
    verify_source_model_identity(original_urdf, original_srdf, record['atlas_model_identity'])
    current = atlas_model_identity(urdf, srdf, resolve)
    if current != record['atlas_model_identity']:
        raise ValueError('ATLAS_RUNTIME_MODEL_IDENTITY_MISMATCH:expected='
            +record['atlas_model_identity']['sha256']+':actual='+current['sha256'])


def migrate_qualification(npz, metadata, receipt, *, scene_path, resolve, validation_id):
    """Offline operation: return a new record after validating the original chain.

    Caller must write to a new filename and obtain review before deployment.
    This function neither resamples seeds nor certifies their current reachability.
    """
    receipt = Path(receipt)
    original = json.loads(receipt.read_text())
    if set(original) != {'qualification', 'model_sha256', 'scene_revision'} or not validation_id:
        raise ValueError('ATLAS_ORIGINAL_QUALIFICATION_REQUIRED')
    urdf, srdf = source_models(receipt.parent, {'source_models': SOURCE_MODELS})
    if raw_model_sha256(urdf, srdf) != original['model_sha256']:
        raise ValueError('ATLAS_SOURCE_RAW_MODEL_MISMATCH')
    qualification = AtlasQualification(**original['qualification'])
    if hashlib.md5(Path(scene_path).read_bytes()).hexdigest() != qualification.scene_tf_hash:
        raise ValueError('ATLAS_SOURCE_SCENE_DEPENDENCY_MISMATCH')
    if hashlib.md5(urdf.encode()).hexdigest() != qualification.urdf_hash:
        raise ValueError('ATLAS_SOURCE_URDF_DEPENDENCY_MISMATCH')
    reader = AtlasProposalReader(npz, metadata, qualification)
    if reader.atlas is None:
        raise ValueError(reader.reason)
    return dict(schema=SCHEMA, qualification=asdict(qualification),
        model_sha256=original['model_sha256'], scene_revision=original['scene_revision'],
        source_models=SOURCE_MODELS.copy(), atlas_model_identity=atlas_model_identity(urdf, srdf, resolve),
        migration=dict(source_receipt_sha256=hashlib.sha256(receipt.read_bytes()).hexdigest(),
                       validation_id=validation_id))


def main():
    import argparse
    import sys
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--atlas-dir',type=Path,required=True)
    parser.add_argument('--scene-file',type=Path,required=True)
    parser.add_argument('--resource-prefix',type=Path,required=True,
                        help='Original qualification resource prefix, never guessed from this process environment.')
    parser.add_argument('--validation-id',required=True)
    parser.add_argument('--output',type=Path,required=True,help='New reviewed candidate; existing files are never replaced.')
    args = parser.parse_args()
    try:
        folder=args.atlas_dir
        record=migrate_qualification(folder/'s20_container_collision_aware.npz',
            folder/'s20_container_collision_aware.yaml',folder/'operation_atlas_qualification.json',
            scene_path=args.scene_file,validation_id=args.validation_id,
            resolve=lambda package,path:args.resource_prefix/package/'share'/package/path)
        with args.output.open('x') as stream:
            stream.write(json.dumps(record,indent=2)+'\n')
        print(json.dumps(dict(passed=True,output=str(args.output),
            source_model_sha256=record['model_sha256'],atlas_model_identity=record['atlas_model_identity']['sha256'],
            resources=len(record['atlas_model_identity']['resources']),
            scope='identity migration only; reviewed source seed qualification retained; no new native motion claim')))
        return 0
    except (OSError,ValueError,KeyError,TypeError) as error:
        print(json.dumps(dict(passed=False,reason=type(error).__name__+':'+str(error))),file=sys.stderr)
        return 1


if __name__=='__main__':
    raise SystemExit(main())
