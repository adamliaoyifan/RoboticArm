"""F publisher and draw acknowledgements for the same-tab viewer. Loopback only."""
import asyncio
from collections import Counter
import csv
import json
import math
import os
from pathlib import Path
import sys
from time import monotonic, monotonic_ns
from types import SimpleNamespace
from unittest.mock import patch

from aiohttp import web
from aiohttp.test_utils import TestServer
from rclpy.serialization import serialize_message
import rclpy

from browser import click
from firefox import firefox
from fixture import SCAN
from replay_backend import Replay
from server import SRC, TOPICS
from study_web import create_app
from test_study_feedback import samples
from watch_study import classify, KINDS

HERE = Path(__file__).resolve().parent
SOURCES = ('joints', 'detection')
STEPS = [(0.,.1), (.05,.1), (.05,.15), (0.,.1)]
DRAW = """(()=>{
  const world=document.getElementById('study-world').contentWindow;
  world.addEventListener('live-drawn',({detail:{pose,detection}})=>{
    const time=performance.now();
    requestAnimationFrame(()=>fetch('/ack',{method:'POST',body:JSON.stringify({
      draw:time,ack:performance.now(),joints:pose?.stamp,detection:detection?.stamp,
      arm:pose?.angles,box:detection?.liveBox,reason:detection?.reason,
      generation:detection?.generation})}));
  });
})()"""


def dump(path, row):
    with path.open('a') as stream:
        print(json.dumps(row, ensure_ascii=False), file=stream)


def side_effects(out):
    with (out/'calls.csv').open() as stream:
        actual = Counter(row['kind'] for row in csv.DictReader(stream))
    sentinels = [('issue',''), ('send_goal_async','/execute'),
                 ('call_async','/vacuum/command_v2'), ('call_async','/apply_planning_scene')]
    with (out/'side_effects.csv').open('x') as stream:
        writer = csv.writer(stream)
        writer.writerow(('kind','actual','offline_sentinel'))
        for kind, case in zip(KINDS, sentinels, strict=True):
            match = int(classify(*case) == kind)
            writer.writerow((kind,actual[kind],match))
            assert match and not actual[kind]


class Workload:
    def __init__(self, node, out):
        self.node, self.out = node, out
        self.writers = {k:node.create_publisher(*TOPICS[k], 5) for k in SOURCES}
        self.frames, self.requests = [], Counter()
        self.sent = {}

    @web.middleware
    async def count(self, request, handler):
        self.requests[request.path] += 1
        return await handler(request)

    async def record(self, request):
        row = dict(await request.json(), received=monotonic_ns())
        self.frames.append(row)
        dump(self.out/'frames.jsonl', row)
        return web.Response()

    async def publish(self, seconds, angle=0., x=.1, mode='', generation=1):
        start = monotonic()
        first = {}
        for tick in range(round(seconds*10)):
            await asyncio.sleep(max(0, start+tick/10-monotonic()))
            stamp = self.node.get_clock().now().nanoseconds
            if mode == 'late':
                stamp -= 900_000_000
            data = samples(stamp, angle, x, generation)
            if mode == 'camera':
                data['detection'].header.frame_id = 'camera'
            if mode == 'top':
                data['detection'].box.height_valid = False
            for key, msg in data.items():
                if key == mode or (key == 'detection' and tick%2):
                    continue
                send = monotonic_ns()
                self.writers[key].publish(msg)
                row = dict(key=key, stamp=str(stamp), ns=send, angle=angle, x=x,
                           generation=generation, mode=mode)
                self.sent[key,str(stamp)] = row
                first.setdefault(key, str(stamp))
                dump(self.out/'published.jsonl',row)
                with (self.out/'input.cdr').open('ab') as stream:
                    binary = serialize_message(msg)
                    stream.write(len(binary).to_bytes(4,'little')+binary)
        await asyncio.sleep(max(0, start+seconds-monotonic()))
        return first

    async def failures(self, page):
        for name in ('joints','detection','camera','top','late','dual'):
            extra = [self.node.create_publisher(*TOPICS[k], 5) for k in SOURCES] if name=='dual' else []
            try:
                await self.publish(3 if name in SOURCES else .8, mode=name)
                last = self.frames[-1]
                await page.screenshot(self.out/(name+'.png'))
                assert bool(last.get('arm')) == (name in ('detection','camera','top')), last
                assert bool(last.get('box')) == (name=='joints'), last
            finally:
                for writer in extra:
                    self.node.destroy_publisher(writer)
            await self.publish(.8,generation=2)
            last = self.frames[-1]
            assert last['arm'] and last['box'] and last['generation']==2, last

    async def run(self, page, backend, phase):
        await page.wait('!document.getElementById("studyViews").hidden')
        await click(page,backend,'3',self.out,'before',False)
        before = backend.read()
        await page.evaluate("document.getElementById('show-world').click()")
        await page.wait("""!!document.getElementById('study-world').contentDocument
                           ?.getElementById('world')""", 25)
        await page.evaluate(DRAW)
        deadline = monotonic() + 25
        previous = None
        while True:
            counts = {key: writer.get_subscription_count() for key, writer in self.writers.items()}
            state = dict(subscriptions=counts, drawn=bool(self.frames))
            if state != previous:
                dump(self.out/'readiness.jsonl', dict(state, ns=monotonic_ns()))
                previous = state
            if self.frames and all(count == 1 for count in counts.values()):
                break
            if monotonic() >= deadline:
                raise TimeoutError(state)
            await asyncio.sleep(.05)
        await self.publish(.8)
        assert self.frames[-1]['arm'] and self.frames[-1]['box']
        await page.screenshot(self.out/'both.png')
        await page.evaluate("document.getElementById('back-study').click()")
        await page.wait('!document.getElementById("confirm").disabled')
        await page.evaluate("document.getElementById('show-world').click()")
        await self.publish(.8)
        if phase != 'perf':
            await self.failures(page)
        for n in range(6 if phase=='perf' else 1):
            for index, (angle,x) in enumerate(STEPS):
                first = await self.publish(1 if phase=='smoke' else 10,angle,x)
                last = self.frames[-1]
                assert math.isclose(last['arm'][0],math.degrees(angle))
                assert last['box']['center'][0]==x
                for key,stamp in first.items():
                    ack = next((f for f in self.frames if f.get(key)==stamp),None)
                    assert ack, (n,index,key,stamp)
                    ms = (ack['received'] - self.sent[key,stamp]['ns'])/1e6
                    dump(self.out/'timing.jsonl',dict(source=key,round=n,step=index,
                         stamp=stamp,ms=ms,raf=ack['ack']-ack['draw']))
                if n==0:
                    await page.screenshot(self.out/f'step-{index}.png')
        for row in self.frames:
            if row.get('arm'):
                source = self.sent['joints',row['joints']]
                assert math.isclose(row['arm'][0], math.degrees(source['angle']))
            if row.get('box'):
                source = self.sent['detection',row['detection']]
                assert row['box']['center']==[source['x'],0.,.21]
                assert source['generation']==row['generation']
        assert self.requests['/study/open']==1 and not self.requests['/study/confirm']
        assert not backend.confirmed and not self.requests['/live/boxes']
        assert backend.read()==before


async def run(node, out, phase):
    backend, work = Replay(), Workload(node,out)
    options = SimpleNamespace(scene=SRC/'luggage_description/config/scene_tf_site_20261210.yaml',
                              observer=SRC/'uld_occ_observer/config/observer.yaml',prescan=SCAN)
    app = create_app(backend,options)
    app.middlewares.append(work.count)
    app.router.add_post('/ack',work.record)
    launch = asyncio.create_subprocess_exec
    children = []

    async def monitored(exe, *args, **kwargs):
        if args[0].endswith('study_live.py'):
            process = await launch(exe,HERE/'monitor.py',out/'calls.csv',*args,**kwargs)
            children.append(process)
            return process
        return await launch(exe,*args,**kwargs)

    try:
        with patch.object(asyncio,'create_subprocess_exec',monitored):
            async with TestServer(app) as server, firefox(out) as page:
                await page.navigate(str(server.make_url('/')))
                try:
                    await work.run(page,backend,phase)
                except Exception:
                    await page.screenshot(out/'failure.png')
                    print(await page.evaluate("document.getElementById('study-world')?.contentDocument.body.innerText"))
                    raise
    finally:
        dump(out/'processes.jsonl',dict(collectors={p.pid:p.returncode for p in children},
                                        paths=work.requests,frames=len(work.frames)))
    assert [p.returncode for p in children]==[0]
    side_effects(out)


if __name__=='__main__':
    assert os.environ.get('ROS_LOCALHOST_ONLY')=='1' and os.environ.get('ROS_DOMAIN_ID')
    rclpy.init(args=[])
    node = rclpy.create_node('viewer_fixture',enable_rosout=False,start_parameter_services=False)
    try:
        asyncio.run(run(node,Path(sys.argv[1]),sys.argv[2]))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
