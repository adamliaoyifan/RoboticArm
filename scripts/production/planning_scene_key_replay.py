"""Replay all recorded IK scene boundaries; no fabricated missing phase inputs.

This isolates scene-key canonicalization. It is NOT a full candidate-generation
or controller replay. Raw scene inputs are checked against boundary hashes.
"""
import argparse
import gzip
import hashlib
import json
import os
from pathlib import Path
import statistics
import time
from types import SimpleNamespace


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prepare',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--cpus',type=int,nargs='+',required=True)
    args=parser.parse_args()
    if args.output.exists():raise ValueError('PRESERVE_PRIOR_RESULTS')
    os.sched_setaffinity(0,args.cpus)
    from rclpy.serialization import deserialize_message
    from luggage_msgs.srv import RefineSnapshotToolTargetV2
    from luggage_planning.joint_operation.search_keys import RequestInputKeys
    import luggage_planning.joint_operation.search_keys as module
    rows=[json.loads(x) for x in (args.prepare/'boundaries.jsonl').read_text().splitlines()]
    snapshots=[];manifest=[]
    for row in rows:
        if row['boundary'] not in ('atlas_ik_request','aperture_ik_request'):continue
        raw=gzip.decompress((args.prepare/row['file']).read_bytes())
        if hashlib.sha256(raw).hexdigest()!=row['sha256']:raise ValueError('INPUT_HASH_MISMATCH')
        request=deserialize_message(raw,RefineSnapshotToolTargetV2.Request)
        scene=bytes(request.scene_cdr)
        # Metadata below is explicit harness metadata. Only the actual raw
        # PlanningScene is the workload; no claim of reconstructing absent pick
        # and retreat snapshots or their original full witness keys.
        snapshots.append(SimpleNamespace(scene_revision='recorded-scene-key-harness',map_revision=0,
            geometry_hash='harness',model_hash=request.model_sha256,world_from_container=None,
            surface_cdr=b'',scene_cdr=scene))
        manifest.append(dict(file=row['file'],raw_sha256=row['sha256'],scene_sha256=hashlib.sha256(scene).hexdigest()))
    results=[];expected=None
    for round_index,order in enumerate(((False,True),(True,False),(False,True))):
        for enabled in order:
            keys=RequestInputKeys(content_reuse=enabled)
            started=time.monotonic();outputs=[keys.scene(value) for value in snapshots];elapsed=time.monotonic()-started
            if expected is None:expected=outputs
            results.append(dict(round=round_index,mode='deduplicated' if enabled else 'reference',
                wall_s=elapsed,keys_equal=outputs==expected,scene_decodes=keys.scene_decodes,
                subtree_hits=keys.scene_text.hits,timing=keys.scene_timing))
    medians={mode:statistics.median(r['wall_s'] for r in results if r['mode']==mode)
             for mode in ('reference','deduplicated')}
    report=dict(scope='Actual recorded IK scenes only; complete 28-candidate 3-phase replay not_evaluated (missing full pick/retreat snapshot boundaries)',
        inputs=manifest,import_source=module.__file__,cpus=args.cpus,results=results,medians=medians,
        reduction=1-medians['deduplicated']/medians['reference'],all_keys_equal=all(r['keys_equal'] for r in results))
    args.output.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:report[k] for k in ('scope','medians','reduction','all_keys_equal')}))


if __name__=='__main__':main()
