"""Local HTTP contract and production BEV adapter, with all robot I/O mocked."""
import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[3]
for source in ('src/sweeper_mcp/src', 'src/application/autolabor_coverage/src'):
    sys.path.insert(0, str(ROOT/source))
from sweeper_mcp.llm import OpenAIClient
from sweeper_mcp.agent import AgentRunner
from sweeper_mcp.ros_backend import ROSBackend
from sweeper_mcp.navigation_grounding import relative_targets


def test_local_request_has_no_cloud_credentials_or_provider_options():
    response = SimpleNamespace(status_code=200, headers={}, json=lambda: {
        'choices': [{'message': {'content': 'ok'}}]})
    with patch.dict(os.environ, {'DEEPSEEK_API_KEY': 'do-not-send-this'}), \
            patch('sweeper_mcp.llm.requests.post', return_value=response) as post:
        client = OpenAIClient(base_url='http://127.0.0.1:18886/v1/', local=True)
        assert client.chat([{'role': 'user', 'content': '状态'}])['content'] == 'ok'
        args, kw = post.call_args
        assert args[0] == 'http://127.0.0.1:18886/v1/chat/completions'
        assert 'Authorization' not in kw['headers']
        assert 'thinking' not in kw['json']


def test_spoken_distance_units_and_axes_are_grounded():
    assert relative_targets('向前走两米，然后向右移动五十厘米') == [(2., 0., None), (0., -.5, None)]
    assert relative_targets('后退500毫米') == [(-.5, 0., None)]
    assert relative_targets('向前走一点') == []


class BevWorld:
    def __init__(self):
        self.data = {'round_id': 'a'*32, 'state': 'IDLE', 'active': False}
        self.calls = []
        self.accept = True
        self.backend = ROSBackend()
        self.backend._visual_backend = 'bev'
        self.backend._ready = True
        self.backend._coverage_busy = lambda: False
        self.backend._snapshot = lambda *a: SimpleNamespace(data=json.dumps(self.data))
        self.backend._rospy = SimpleNamespace(is_shutdown=lambda: False,
            wait_for_service=lambda *a, **kw: None, ServiceProxy=self.proxy)

    def proxy(self, service, _type):
        def invoke():
            self.calls.append(service)
            if service == '/bev_cleaner/start' and self.accept:
                self.data.update(round_id='b'*32, state='PLANNING', active=True)
            if service == '/bev_cleaner/cancel':
                self.data.update(state='CANCELLED', active=False)
            return SimpleNamespace(success=self.accept, message='accepted' if self.accept else '没有可见目标')
        return invoke


def test_bev_dispatch_and_cancel_use_current_round_and_real_services():
    world = BevWorld()
    started = world.backend.start_spot_cleaning()
    assert not started.is_error
    assert json.loads(started.text)['round_id'] == 'b'*32
    assert world.calls == ['/bev_cleaner/start']
    assert not world.backend.stop_spot_cleaning().is_error
    assert world.calls[-1] == '/bev_cleaner/cancel'


def test_rejected_start_and_foreign_round_are_not_claimed():
    world = BevWorld()
    world.accept = False
    assert world.backend.start_spot_cleaning().is_error
    assert not world.backend._ai_visual_owned
    world.accept = True
    assert not world.backend.start_spot_cleaning().is_error
    world.data['round_id'] = 'c'*32
    assert world.backend.stop_spot_cleaning().is_error
    assert '/bev_cleaner/cancel' not in world.calls


def test_bev_wait_distinguishes_complete_partial_and_changed_round():
    runner = AgentRunner.__new__(AgentRunner)
    runner.visual_wait_timeout = .05
    runner._check_cancelled = lambda: None
    runner._emit = lambda *a, **kw: None
    runner.tool_text_limit = 1500
    runner.poll_interval = .001
    for state, identity, expected in [('COMPLETE', 'b'*32, True), ('PARTIAL', 'b'*32, False),
                                       ('FAILED', 'b'*32, False), ('COMPLETE', 'c'*32, False)]:
        data = {'backend': 'bev', 'round_id': identity, 'state': state, 'active': False,
                'passed_count': 1, 'pickup_verified': False}
        runner.mcp = SimpleNamespace(call_tool=lambda *a, **kw: {'text': json.dumps(data), 'is_error': False})
        ok, detail = runner._poll_visual(json.dumps({'backend': 'bev', 'round_id': 'b'*32}))
        assert ok == expected
        if ok:
            assert json.loads(detail)['pickup_verified'] is False
