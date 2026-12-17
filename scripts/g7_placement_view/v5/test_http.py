from types import SimpleNamespace

import pytest
from aiohttp import web
from study_web import StudyPage


class Backend:
    def __init__(self):
        self.calls = []
        self.view = SimpleNamespace(session_id='test', version=2, state='REVIEWED')

    def read(self):
        return self.view

    def candidate(self, op, **data):
        self.calls.append(op)
        return data

    def cancel(self, session_id, version):
        self.view.state='SELECTABLE'


def test_page_binding():
    backend=Backend()
    page=StudyPage(backend, placement=True)
    page.key='operator'
    fields=dict(session_id='test',version=2,catalog_id='c',placement_id='p',request_id='r')
    with pytest.raises(web.HTTPForbidden):
        page.action('choose',fields,'replaced')
    for change in [dict(session_id='other'),dict(version=1),dict(request_id='..')]:
        with pytest.raises(web.HTTPException):
            page.action('choose',fields | change,page.key)
    assert not backend.calls
    assert page.action('choose',fields,page.key)==fields
    page.action('open',{},None)
    with pytest.raises(web.HTTPConflict):
        page.action('choose',fields,page.key)
    assert backend.calls==['choose']
