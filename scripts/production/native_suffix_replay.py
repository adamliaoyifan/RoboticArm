"""Replay recorded native suffix checks with request-local deduplication.

This measures geometric checker/key costs, not full execution gap latency.
No controller is created; every result has execution_authorized=false.
"""
import argparse, copy, gzip, hashlib, json, os
from pathlib import Path
import subprocess, threading, time
from connection_backend_replay import stop

ROOT=Path(__file__).resolve().parents[2]


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run',type=Path,required=True)
    p.add_argument('--evidence',type=Path,required=True)
    p.add_argument('--cpus',type=int,nargs='+',required=True)
    p.add_argument('--domain',type=int,default=206)
    args=p.parse_args();args.evidence.mkdir(parents=True,exist_ok=False)
    os.sched_setaffinity(0,args.cpus)
    os.environ['ROS_DOMAIN_ID']=str(args.domain);os.environ['ROS_LOCALHOST_ONLY']='1'
    import rclpy,yaml
    from rclpy.serialization import deserialize_message
    from luggage_msgs.srv import ValidateRouteV2
    from luggage_planning.joint_operation.certification import EndpointModel
    from luggage_planning.joint_operation.revalidation import NativeOperationRevalidationPort
    from luggage_planning.joint_operation.native_witness_cache import NativeWitnessCache, geometric_request_key
    prepare=args.run/'runtime/prepare'
    boundaries=[json.loads(x) for x in (prepare/'boundaries.jsonl').read_text().splitlines()]
    def read(folder,row):
        raw=gzip.decompress((folder/row['file']).read_bytes())
        if hashlib.sha256(raw).hexdigest()!=row['sha256']:raise ValueError('INPUT_HASH_MISMATCH')
        return raw
    xml=read(prepare,next(r for r in boundaries if r['boundary']=='postprocess_postprocess_input_model.urdf')).decode()
    srdf=read(prepare,next(r for r in boundaries if r['boundary']=='postprocess_postprocess_input_model.srdf')).decode()
    folders=list((args.run/'runtime/execution').glob('*/manifest.json'))
    if len(folders)!=1:raise ValueError('EXACT_ONE_EXECUTION_REQUIRED')
    directory=folders[0].parent
    rows=json.loads(folders[0].read_text())['records']
    inputs=[(r,read(directory,r)) for r in rows if r['file'].split('_',1)[1]=='request.gz']
    if len(inputs)!=9:raise ValueError('EXACT_NINE_NATIVE_REQUESTS_REQUIRED')
    model=EndpointModel(xml,srdf,position_tolerance_m=.002,orientation_tolerance_rad=.02)
    manifest=dict(scope=__doc__,model_sha256=model.model_sha256,cpus=args.cpus,domain=args.domain,
        inputs=[dict(file=r['file'],sha256=r['sha256']) for r,_ in inputs],results=[],execution_authorized=False,
        source_revision=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    output=args.evidence/'manifest.json'
    output.write_text(json.dumps(manifest,indent=2)+'\n')
    params=args.evidence/'parameters.yaml'
    params.write_text(yaml.safe_dump({'validate_route_v2':{'ros__parameters':dict(robot_description=xml,robot_description_semantic=srdf)}}))
    log=(args.evidence/'node.log').open('w')
    process=subprocess.Popen([str(ROOT/'install/luggage_planning/lib/luggage_planning/validate_route_node'),
        '--ros-args','--params-file',str(params)],stdout=log,stderr=subprocess.STDOUT)
    rclpy.init();node=rclpy.create_node('native_suffix_replay')
    executor=rclpy.executors.SingleThreadedExecutor();executor.add_node(node)
    worker=threading.Thread(target=executor.spin);worker.start()
    (args.evidence/'payloads').mkdir(); records=[]
    def record(kind,raw):
        digest=hashlib.sha256(raw).hexdigest();path=args.evidence/'payloads'/(digest+'.gz')
        if not path.exists():path.write_bytes(gzip.compress(raw,mtime=0))
        records.append(dict(kind=kind,sha256=digest,bytes=len(raw)))
    port=NativeOperationRevalidationPort(node,model,velocity_limits=(.314,)*6,
        acceleration_limits=(.314,)*6,release_drop_m=.05,start_tolerance_rad=.01,recorder=record)
    try:
        if not port.client.wait_for_service(timeout_sec=10.):raise RuntimeError('NATIVE_NOT_READY')
        for round_index,order in enumerate((('reference','deduplicated','prefetched'),('deduplicated','prefetched','reference'),('prefetched','reference','deduplicated'))):
            for mode in order:
                cache=NativeWitnessCache();samples=[];began=time.monotonic()
                for row,raw in inputs:
                    request=deserialize_message(raw,ValidateRouteV2.Request)
                    deadline=time.monotonic()+30.;started=time.monotonic()
                    try:
                        if mode=='reference':
                            original=port._calculate(request,deadline=deadline,cancelled=lambda:False);reuse='call'
                        else:
                            key=geometric_request_key(request,model.model_sha256,scene_text=cache.scene_text)
                            original,reuse=cache.run(key,lambda:port._calculate(request,deadline=deadline,cancelled=lambda:False),deadline=deadline,cancelled=lambda:False)
                        result=dict(file=row['file'],valid=True,reuse=reuse,wall_s=time.monotonic()-started,
                            original_validation_id=hashlib.sha256(b''.join(original)).hexdigest())
                    except Exception as error:
                        result=dict(file=row['file'],valid=False,reason=str(error),wall_s=time.monotonic()-started)
                    samples.append(result)
                    if mode=='prefetched' and result['valid'] and len(request.legs)>1 and request.legs[0].load_state_index==request.legs[1].load_state_index:
                        following=copy.deepcopy(request);following.legs=following.legs[1:]
                        limit=time.monotonic()+5.
                        try:
                            key=geometric_request_key(following,model.model_sha256,scene_text=cache.scene_text)
                            cache.run(key,lambda:port._calculate(following,deadline=limit,cancelled=lambda:False),deadline=limit,cancelled=lambda:False)
                        except Exception as error:result['prefetch_reason']=str(error)
                manifest['results'].append(dict(round=round_index,mode=mode,wall_s=time.monotonic()-began,
                    samples=samples,cache_calls=cache.calls,cache_hits=cache.hits,records=list(records)))
                records.clear();output.write_text(json.dumps(manifest,indent=2)+'\n')
    except Exception as error:
        manifest['error']=str(error)
    finally:
        executor.shutdown(timeout_sec=3.);worker.join(timeout=3.)
        node.destroy_node();rclpy.shutdown();stop(process);log.close()
        manifest['teardown']=dict(worker_joined=not worker.is_alive(),native_exit=process.returncode)
        output.write_text(json.dumps(manifest,indent=2)+'\n')
    print(json.dumps([dict(mode=r['mode'],round=r['round'],wall_s=r['wall_s'],valid=sum(x['valid'] for x in r['samples']),calls=r['cache_calls'],hits=r['cache_hits']) for r in manifest['results']]))


if __name__=='__main__':main()
