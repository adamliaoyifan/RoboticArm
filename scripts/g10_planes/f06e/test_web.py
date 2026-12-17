import asyncio
from copy import deepcopy
from unittest import IsolatedAsyncioTestCase
from aiohttp.test_utils import TestClient, TestServer

from replay_backend import Replay
from study_web import create_app


class WebTest(IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.backend = Replay()
        self.client = TestClient(TestServer(create_app(self.backend)))
        await self.client.start_server()
        self.addAsyncCleanup(self.client.close)
        self.headers = {'Origin': str(self.client.make_url('/')).rstrip('/')}
        self.headers['X-Study-Key'] = (await self.post('open'))['key']

    async def post(self, op, body=None, status=200, headers=None):
        async with self.client.post('/study/'+op, json=body or {},
                                    headers=headers or self.headers) as response:
            self.assertEqual(response.status, status, (op, await response.text()))
            if status == 200:
                return await response.json()
            self.assertEqual(self.backend.calls, [])

    def ref(self):
        view = self.backend.read()
        return dict(session_id=view.session_id, version=view.version)

    async def select(self):
        x, y = self.backend.center('3')
        selected = await self.post('select', dict(self.ref(), x=x, y=y))
        self.assertEqual(selected['face_id'], '3')
        return dict(self.ref(), confirmation_id=selected['confirmation_id'])

    async def test_origin_credential_and_extra_fields(self):
        body = await self.select()
        for headers in [dict(self.headers, Origin='https://remote.example'),
                        dict(self.headers, Host='local.attacker'), {'Origin': self.headers['Origin']}]:
            await self.post('confirm', body, 403, headers)
        await self.post('confirm', dict(body, pose=[0, 0, 0]), 400)
        await self.post('confirm', dict(body, confirmation_id='other'), 409)
        await self.post('select', dict(self.ref(), x=True, y=2), 400)
        await self.post('open')
        await self.post('confirm', body, 403)

    async def test_stale_cancel_and_overlap(self):
        body = await self.select()
        await self.post('cancel', self.ref())
        await self.post('confirm', body, 409)
        body = await self.select()
        self.backend.box.evidence.restored_revision += 1
        await self.post('confirm', body, 409)
        old = deepcopy(self.backend.box.measured)
        self.backend.box.measured['1'] = old['3']
        x, y = self.backend.center('3')
        for i, j, expected in [(x, y, 'OVERLAP'), (0, 0, 'UNMEASURED'),
                                (-1, 0, 'OUT_OF_BOUNDS'), (149, 0, 'OUT_OF_BOUNDS')]:
            data = await self.post('select', dict(self.ref(), x=i, y=j))
            self.assertEqual(data['diagnostic'], expected)
            self.assertFalse(data['confirmation_id'])
        self.assertEqual(self.backend.calls, [])

    async def test_expired_response(self):
        original = self.backend.select

        def changed(request):
            reply = original(request)
            self.backend.box.evidence.restored_revision += 1
            return reply

        self.backend.select = changed
        x, y = self.backend.center('3')
        await self.post('select', dict(self.ref(), x=x, y=y), 409)

    async def test_double_confirm(self):
        body = await self.select()
        async def post():
            async with self.client.post('/study/confirm', json=body, headers=self.headers) as reply:
                return reply.status
        self.assertEqual(sorted(await asyncio.gather(post(), post())), [200, 409])
        self.assertEqual(len(self.backend.confirmed), 1)
        self.assertEqual(self.backend.calls, ['capture', 'prepare'])
