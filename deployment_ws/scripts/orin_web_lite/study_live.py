"""A private Unix HTTP transport for three read-only resources, separate from study RPC."""
import argparse
import asyncio
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

from aiohttp import ClientError, ClientSession, ClientTimeout, UnixConnector, web


class StudyLive:
    def __init__(self, app, options):
        self.options = options
        app.cleanup_ctx.append(self.run)
        for path in ('model', 'mesh', 'frame'):
            app.router.add_get('/live/' + path, self.proxy)

    async def run(self, app):
        # The 0700 directory also prevents a different uid replacing the endpoint.
        with TemporaryDirectory(prefix='study-', dir='/tmp') as folder:
            path = self.path = Path(folder) / 'live.sock'
            args = [sys.executable, __file__, str(path), str(self.options.scene),
                    str(self.options.observer)]
            if self.options.prescan:
                args.append(str(self.options.prescan))
            child = self.child = await asyncio.create_subprocess_exec(
                *args, stdin=asyncio.subprocess.PIPE)
            try:
                async with ClientSession(connector=UnixConnector(path=str(path)),
                                         timeout=ClientTimeout(total=5)) as self.client:
                    yield
            finally:
                child.stdin.close()
                try:
                    await asyncio.wait_for(child.wait(), 5)
                except asyncio.TimeoutError:
                    child.kill()
                    await child.wait()

    async def proxy(self, request):
        if (request.remote != '127.0.0.1' or request.host !=
                f'127.0.0.1:{request.transport.get_extra_info("sockname")[1]}'):
            raise web.HTTPForbidden()
        if request.path != '/live/frame':
            # Cold mesh loading can outlast the first page request.
            for _ in range(100):
                if self.path.exists() or self.child.returncode is not None:
                    break
                await asyncio.sleep(.05)
        try:
            async with self.client.get('http://localhost' + request.path, params=request.query,
                                       allow_redirects=False) as upstream:
                if upstream.status != 200:
                    raise web.HTTPServiceUnavailable()
                reply = web.Response(body=await upstream.read(), content_type=upstream.content_type,
                                     headers={'Cache-Control': 'no-store'})
                if request.path == '/live/mesh':
                    reply.enable_compression()
                return reply
        except (ClientError, asyncio.TimeoutError):
            raise web.HTTPServiceUnavailable(text='LIVE_UNAVAILABLE')


async def collect(args):
    from server import load_live, spin
    from packing_review.study_web import peer

    @web.middleware
    async def local(request, handler):
        peer(request.transport.get_extra_info('socket'))
        return await handler(request)

    app = web.Application(middlewares=[local])
    live = load_live(args, app, study=True)
    runner = web.AppRunner(app, access_log=None)
    await runner.setup()
    try:
        await web.UnixSite(runner, path=str(args.path)).start()
        # EOF also stops the collector when the parent dies without cleanup.
        loop = asyncio.get_running_loop()
        task = loop.create_task(spin(live))
        loop.add_reader(sys.stdin, task.cancel)
        try:
            await task
        except asyncio.CancelledError:
            pass
        finally:
            loop.remove_reader(sys.stdin)
    finally:
        await runner.cleanup()
        live.node.destroy_node()


if __name__ == '__main__':
    import cv2
    import rclpy

    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    parser = argparse.ArgumentParser()
    for name in ('path', 'scene', 'observer'):
        parser.add_argument(name, type=Path)
    parser.add_argument('prescan', nargs='?', type=Path)
    options = parser.parse_args()
    cv2.setNumThreads(1)
    rclpy.init(args=[])
    try:
        asyncio.run(collect(options))
    finally:
        rclpy.try_shutdown()
