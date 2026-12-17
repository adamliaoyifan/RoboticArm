"""Drive a throwaway headless Firefox via WebDriver BiDi, loopback only."""
import asyncio
from base64 import b64decode
from contextlib import asynccontextmanager
import json
import os
from pathlib import Path
import socket
import tempfile
import time

from aiohttp import ClientSession, ClientConnectorError


class Browser:
    def __init__(self, ws):
        self.ws = ws
        self.counter = 0

    async def call(self, method, **params):
        self.counter += 1
        await self.ws.send_json(dict(id=self.counter, method=method, params=params))
        while True:
            data = await self.ws.receive_json(timeout=60)
            if data.get('id') == self.counter:
                if data['type'] != 'success':
                    raise RuntimeError(data)
                return data['result']

    async def evaluate(self, code):
        data = await self.call('script.evaluate', target={'context': self.context},
                               expression='(async()=>JSON.stringify(await (' + code + ')))()',
                               awaitPromise=True)
        if data['type'] != 'success':
            raise RuntimeError(data)
        value = data['result'].get('value')
        return json.loads(value) if value is not None else None

    async def wait(self, condition, timeout=10):
        end = time.monotonic() + timeout
        while not await self.evaluate(condition):
            if time.monotonic() > end:
                raise TimeoutError((condition, await self.evaluate('document.body.innerText')))
            await asyncio.sleep(.05)

    async def navigate(self, url):
        assert url.startswith('http://127.0.0.1:')
        await self.call('browsingContext.navigate', context=self.context, url=url, wait='complete')

    async def screenshot(self, path):
        result = await self.call('browsingContext.captureScreenshot', context=self.context,
                                 origin='document')
        path.write_bytes(b64decode(result['data']))


@asynccontextmanager
async def firefox(out):
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    with tempfile.TemporaryDirectory() as folder, (out/'firefox.log').open('a') as log:
        Path(folder, 'user.js').write_text(
            'user_pref("browser.shell.checkDefaultBrowser", false);\n'
            'user_pref("browser.startup.homepage", "about:blank");\n'
            'user_pref("network.proxy.type", 0);\n'
            'user_pref("datareporting.healthreport.uploadEnabled", false);\n')
        proc = await asyncio.create_subprocess_exec(
            'firefox', '--headless', '--no-remote', '--profile', folder,
            '--remote-debugging-port', str(port), 'about:blank', stdout=log, stderr=log,
            env={**os.environ, 'MOZ_HEADLESS': '1'})
        try:
            async with ClientSession() as client:
                end = time.monotonic() + 30
                while True:
                    try:
                        ws = await client.ws_connect(f'http://127.0.0.1:{port}/session', max_msg_size=16<<20)
                        break
                    except ClientConnectorError:
                        if time.monotonic() > end or proc.returncode is not None:
                            raise
                        await asyncio.sleep(.1)
                async with ws:
                    page = Browser(ws)
                    await page.call('session.new', capabilities={})
                    page.context = (await page.call('browsingContext.getTree'))['contexts'][0]['context']
                    await page.call('browsingContext.setViewport', context=page.context,
                                    viewport={'width': 1280, 'height': 800}, devicePixelRatio=1)
                    yield page
        finally:
            if proc.returncode is None:
                proc.terminate()
            await asyncio.wait_for(proc.wait(), 10)
