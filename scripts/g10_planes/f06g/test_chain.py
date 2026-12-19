"""J+ renderer -> actual O and pickup services -> two local browser confirmations."""
import asyncio
import json
import os
from time import monotonic
from types import SimpleNamespace

import numpy as np
import pytest
from aiohttp.test_utils import TestServer
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import Image
from luggage_msgs.msg import YoloDetections
from luggage_msgs.srv import SelectStudyFace, ConfirmStudyFace

from firefox import firefox
from study_web import create_app
from packing_review.study_web import LocalWeb, serve
from packing_review.study_dashboard import Dashboard
from study_frames import Continuity, join_frame
from test_plus import run_pair, observer_owner, prepare_stack, native_stack, pickup_detector, render


def sensors(path, sample, track=None):
    depth = deserialize_message((path/'4_depth.cdr').read_bytes(), Image)
    w, h = depth.width, depth.height
    region = SimpleNamespace(image_size=(w,h), bbox=(0,0,w,h))
    if track is None:
        track = Continuity(sample.domain.instance_id, sample.domain.generation, region.bbox, depth.header.frame_id)
    with (path/'observations.jsonl').open('w') as log:
        for i in range(5):
            yolo = deserialize_message((path/f'{i}_yolo.cdr').read_bytes(), YoloDetections)
            print(json.dumps(track.observe(yolo)), file=log)
    # The J renderer has no color camera. This labelled display uses its depth only.
    values = np.frombuffer(depth.data, '<u2').reshape(h,w)
    pixels = np.where(((values > 0) & (values < 900))[:,:,None], [240,145,170], [40,48,65]).astype('uint8')
    import cv2
    cv2.putText(pixels, 'J+ synthetic depth', (10,28), 0, .7, (255,255,255), 2)
    image = Image(header=depth.header, width=w, height=h, step=3*w, encoding='rgb8', data=pixels.tobytes())
    return join_frame(image, depth, yolo, region, depth.header.frame_id,
                      sample.detection, sample.domain, sample.suction), track


class BrowserRun(Dashboard):
    def __init__(self, session, snapshot, surface, initial, fresh, directory):
        self.directory, self.fresh = directory, fresh
        frame, self.track = sensors(directory/'initial', initial)
        capture = SimpleNamespace(session=session, captured=snapshot, surface=surface, initial=frame,
                                  fresh=None, diagnostic='')
        super().__init__(capture, directory.parent/'study')
        self.responses = []

    def confirm(self, request):
        reply = super().confirm(request)
        self.responses.append(reply)
        (self.directory/'reply.cdr').write_bytes(serialize_message(reply))
        return reply

    def validate_fresh(self, sample):
        self.capture.fresh, _ = sensors(self.directory/'fresh', sample, self.track)
        assert self.track.last_stamp_ns == sample.robot_state_stamp_ns


async def click(backend, x, y):
    out = backend.directory
    nx, ny, _ = backend.capture.captured.volume.dimensions_xyz
    async with TestServer(create_app(LocalWeb(out))) as server, firefox(out) as page:
        await page.navigate(str(server.make_url('/')))
        try:
            await page.wait('!document.getElementById("studyViews").hidden')
            await page.evaluate(f"""(()=>{{
              const flat=document.getElementById('elevation'),rect=flat.getBoundingClientRect();
              flat.dispatchEvent(new MouseEvent('click',{{clientX:rect.left+({x}+.5)*rect.width/{nx},
                 clientY:rect.bottom-({y}+.5)*rect.height/{ny}, bubbles:true}}));
            }})()""")
            await page.wait('!document.getElementById("confirm").disabled')
            assert not backend.responses
            selected = backend.read()
            assert selected.selected.face_id == str(backend.capture.surface.plane_id[y,x])
            await page.screenshot(out/'selected.png')
            start = monotonic()
            await page.evaluate('document.getElementById("confirm").click()')
            await page.wait('!document.getElementById("studyReport").hidden', 45)
            elapsed = monotonic()-start
            text = await page.evaluate('document.getElementById("studyReport").innerText')
            (out/'browser.json').write_text(json.dumps(dict(seconds=elapsed, text=text,
                face=selected.selected.face_id, session=selected.session_id), ensure_ascii=False))
            await page.evaluate('document.getElementById("studyReport").scrollIntoView()')
            await page.screenshot(out/'report.png')
            assert 'STUDY_VERIFIED' in text and '不可执行' in text and '已选' in text
            assert text.count('NATIVE_RECHECK_VERIFIED') == 6
            assert len(backend.responses) == len(backend.fresh) == 1
            return backend.responses[0].result
        except Exception:
            await page.screenshot(out/'failure.png')
            raise


@pytest.mark.parametrize('prepare_stack', ['pickup_detector_observer'], indirect=True)
@pytest.mark.parametrize('observer_owner', [render], indirect=True)
def test_web_pair(prepare_stack, observer_owner, pickup_detector):
    assert os.environ['ROS_LOCALHOST_ONLY'] == '1'
    history = []

    def interact(session, snapshot, surface, initial, fresh, directory, x, y):
        backend = BrowserRun(session, snapshot, surface, initial, fresh, directory)
        interact.validate_fresh = backend.validate_fresh
        view = backend.read()
        if history:
            old = history[-1]
            assert old.evidence.instance_id != view.evidence.instance_id
            assert view.evidence.restored_revision > old.evidence.restored_revision
            assert view.evidence.restored_sha256 != old.evidence.restored_sha256
            stale = dict(session_id=old.session_id, version=old.version)
            assert session.select(SelectStudyFace.Request(x=x,y=y,**stale)).diagnostic == 'STALE_VIEW'
            assert session.confirm(ConfirmStudyFace.Request(**stale)).diagnostic == 'STALE_VIEW'
            assert not fresh
        with serve(directory, backend):
            result = asyncio.run(click(backend, x, y))
        history.append(backend.read())
        return result

    run_pair(prepare_stack, pickup_detector, interact=interact)
    assert len(history) == 2
    assert history[0].selected.mask_sha256 != history[1].selected.mask_sha256
