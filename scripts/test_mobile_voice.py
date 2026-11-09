#!/usr/bin/env python3
"""Phone transport/dispatch tests. No ROS imports and no robot commands."""
import json
from http.server import ThreadingHTTPServer
import threading
import time
import unittest
from unittest.mock import patch
import uuid
import requests

import mobile_voice_server as module


class Robot:
    def __init__(self):
        self.calls = []
        self.events = []
    def snapshot(self):
        return {'ai': {'task_active': False, 'control_authorized': False},
                'connected': True, 'events': list(self.events)}
    def submit(self, text):
        self.calls.append(text)
        identity = str(uuid.uuid4())
        self.events.append({'request_id': identity, 'kind': 'FINAL', 'state': 'PREVIEW', 'description': '预览'})
        return identity
    def cancel(self, identity):
        self.calls.append(('cancel', identity))


class ASR:
    def __init__(self):
        self.entered = threading.Event()
        self.release = threading.Event()
        self.release.set()
    def start(self):
        pass
    def request(self, *args, **kwargs):
        self.entered.set()
        assert self.release.wait(3)
        return {'transcript': '查看导航状态'}


class PhoneTests(unittest.TestCase):
    def setUp(self):
        self.robot, self.asr = Robot(), ASR()
        self.gateway = module.PhoneGateway(self.robot, self.asr)
        self.server = ThreadingHTTPServer(('127.0.0.1', 0), module.handler_class(self.gateway, 'test-connection'))
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.url = 'http://127.0.0.1:%d' % self.server.server_port
        self.client = requests.Session()
        self.client.trust_env = False
        self.client.headers['Authorization'] = 'Bearer test-connection'

    def tearDown(self):
        self.asr.release.set()
        self.server.shutdown()
        self.server.server_close()
        self.client.close()

    def finish(self, identity):
        deadline = time.monotonic()+3
        while time.monotonic() < deadline:
            job = self.gateway.job(identity)
            if job['state'] in module.TERMINAL:
                return job
            time.sleep(.01)
        self.fail('job did not finish')

    def test_missing_connection_key_never_dispatches(self):
        self.client.headers.pop('Authorization')
        self.assertEqual(self.client.get(self.url+'/api/status', timeout=2).status_code, 401)
        self.assertEqual(self.client.post(self.url+'/api/text', json={'id': str(uuid.uuid4()), 'text': '前进2米'}, timeout=2).status_code, 401)
        self.assertEqual(self.robot.calls, [])

    def test_duplicate_upload_id_submits_only_once(self):
        data = {'id': str(uuid.uuid4()), 'text': '查看导航状态'}
        for _ in range(2):
            self.assertEqual(self.client.post(self.url+'/api/text', json=data, timeout=2).status_code, 200)
        self.assertEqual(self.finish(data['id'])['state'], 'PREVIEW')
        self.assertEqual(self.robot.calls, [data['text']])
        data['text'] = '清扫垃圾'
        self.assertEqual(self.client.post(self.url+'/api/text', json=data, timeout=2).status_code, 400)
        self.assertEqual(len(self.robot.calls), 1)

    def test_cross_origin_and_arbitrary_files_are_rejected(self):
        self.assertEqual(self.client.get(self.url+'/api/status', headers={'Origin': 'https://elsewhere.invalid'}, timeout=2).status_code, 403)
        self.assertEqual(self.client.get(self.url+'/../config/mobile_voice.json', timeout=2).status_code, 404)

    def test_cancel_during_transcription_does_not_submit_late_text(self):
        identity = str(uuid.uuid4())
        self.asr.release.clear()
        with patch.object(module, 'decode_audio', return_value=b'\0'*16000):
            self.gateway.submit(identity, b'fake-audio', True)
            self.assertTrue(self.asr.entered.wait(1))
            self.gateway.cancel(identity)
            self.asr.release.set()
            self.assertEqual(self.finish(identity)['state'], 'CANCELLED')
            time.sleep(.03)
        self.assertEqual(self.robot.calls, [])

    def test_audio_transcript_uses_existing_submission_once(self):
        identity = str(uuid.uuid4())
        with patch.object(module, 'decode_audio', return_value=b'\0'*16000):
            self.gateway.submit(identity, b'fake-audio', True)
            job = self.finish(identity)
        self.assertEqual(job['transcript'], '查看导航状态')
        self.assertEqual(self.robot.calls, ['查看导航状态'])
        self.assertEqual(job['state'], 'PREVIEW')

    def test_malformed_audio_never_reaches_navigation(self):
        identity = str(uuid.uuid4())
        self.gateway.submit(identity, b'not an audio container', True)
        job = self.finish(identity)
        self.assertEqual(job['state'], 'FAILED')
        self.assertEqual(self.robot.calls, [])


if __name__ == '__main__':
    unittest.main()
