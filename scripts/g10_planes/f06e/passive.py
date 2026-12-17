"""Exercise the original Web Lite app with a local node stub and real scene + archived surface."""
import asyncio
from contextlib import asynccontextmanager
import json
import os
from pathlib import Path
import sys
import time
from types import SimpleNamespace
from unittest.mock import Mock, patch

import aiohttp
import numpy as np
from firefox import firefox
from live_scene import LiveScene, encode_grid
import server


@asynccontextmanager
async def passive(out):
    source = Path(os.environ['G7_PLAN']).parents[1]/'status/evidence/g10-planes-g6/v3/F03B/live3/candidate'
    with np.load(source/'layer.npz') as data:
        grid = encode_grid(data['z']-.53, data['state']=='occupied')
    node = Mock()
    node.get_clock().now.side_effect = lambda: SimpleNamespace(nanoseconds=time.monotonic_ns())
    revision = 1947

    def tick(scene, clock):
        nonlocal revision
        scene.subscription = True
        if clock <= scene.want_height and clock > scene.next_read:
            revision += 1
            scene.key = f'2/{revision}'
            scene.height = grid
            scene.height_stamp = time.monotonic_ns()
            scene.next_read = clock + .12

    args = SimpleNamespace(scene=server.SRC/'luggage_description/config/scene_tf_site_20261210.yaml',
                           observer=server.SRC/'uld_occ_observer/config/observer.yaml',
                           review=out, prescan=None, port=0, host='127.0.0.1')
    started = asyncio.get_running_loop().create_future()
    start = server.web.TCPSite.start

    async def listen(site):
        await start(site)
        started.set_result(site._server.sockets[0].getsockname()[1])

    with patch.object(server, 'rclpy') as ros, patch.object(LiveScene, 'tick', tick), \
            patch.object(server.web.TCPSite, 'start', listen):
        ros.create_node.return_value = node
        ros.ok.return_value = True
        task = asyncio.create_task(server.serve(args))
        try:
            await asyncio.wait([started, task], return_when=asyncio.FIRST_COMPLETED, timeout=60)
            if task.done():
                await task
            yield f'http://127.0.0.1:{started.result()}/'
        finally:
            ros.ok.return_value = False
            await task


async def run(out, tag, count):
    async with passive(out) as url, firefox(out) as page:
        async with aiohttp.ClientSession() as client:
            async with client.post(url+'study/confirm', json={}) as response:
                assert response.status == 404
        await page.navigate(url)
        await page.wait('document.getElementById("mode").onchange!==null')
        await page.evaluate("""(()=>{
          const mode=document.getElementById('mode');
          mode.value='occ';mode.onchange();
          window.samples=[];
          new MutationObserver(()=>{
            const map=document.getElementById('map').textContent;
            const last=performance.getEntriesByType('resource').filter(e=>
              e.name.includes('/live/frame')&&e.decodedBodySize>58000).at(-1);
            if(!last||!map.startsWith('R')||last===window.prev)return;
            window.prev=last;
            requestAnimationFrame(()=>requestAnimationFrame(()=>samples.push(
              {ms:performance.now()-last.startTime,revision:map,bytes:last.decodedBodySize})));
          }).observe(document.getElementById('map'),{childList:true});
        })()""")
        await page.wait(f'samples.length>={count}', 25)
        timings = await page.evaluate(f'samples.slice(0,{count})')
        with (out/'events.jsonl').open('a') as stream:
            for row in timings:
                print(json.dumps(dict(row, ns=time.monotonic_ns(), label=tag)), file=stream)
        await page.screenshot(out/f'passive-{tag}.png')


if __name__ == '__main__':
    asyncio.run(run(Path(sys.argv[1]), sys.argv[2], int(sys.argv[3])))
