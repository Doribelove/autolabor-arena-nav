#!/usr/bin/env python3
"""LAN HTTPS PWA gateway. All robot operations use the existing Qt AI services."""
import base64
from collections import deque
import hashlib
import hmac
import json
import os
from pathlib import Path
import signal
import ssl
import subprocess
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit
import uuid

ROOT = Path(__file__).resolve().parents[1]
STATE = ROOT/'runtime/mobile_voice'
WEB = ROOT/'src/sweeper_mcp/mobile'
MAX_UPLOAD = 4*1024*1024
TERMINAL = {'SUCCEEDED', 'FAILED', 'PREVIEW', 'ANSWERED', 'NEEDS_CLARIFICATION', 'CANCELLED'}


def decode_audio(content):
    if not content or len(content) > MAX_UPLOAD:
        raise ValueError('录音为空或超过4MB')
    with tempfile.TemporaryDirectory(prefix='phone-audio-', dir=str(STATE)) as directory:
        path = Path(directory)/'upload.audio'
        path.write_bytes(content)
        result = subprocess.run(['ffmpeg', '-v', 'error', '-nostdin', '-protocol_whitelist', 'file,pipe',
            '-format_whitelist', 'matroska,webm,mov,mp4,m4a,3gp,3g2,mj2,wav,ogg,mp3',
            '-i', str(path), '-t', '30.1', '-vn', '-ac', '1', '-ar', '16000', '-f', 's16le', 'pipe:1'],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=15)
    if result.returncode or not 9600 <= len(result.stdout) <= 960000:
        raise ValueError('无法解码录音，请录制0.3～30秒语音后重试')
    return result.stdout


class ROSConnection:
    def __init__(self):
        import rospy
        from sweeper_mcp.msg import AiControlStatus, AiEvent
        from sweeper_mcp.srv import SubmitAiText, CancelAiTask, SetAiAuthorization
        self.rospy = rospy
        self.lock = threading.Lock()
        self.status = {}
        self.received = 0.
        self.events = deque(maxlen=300)
        self.token = os.environ['SWEEPER_AI_SESSION_TOKEN']
        rospy.init_node('mobile_voice_gateway', disable_signals=True)
        self.subscribers = [rospy.Subscriber('/sweeper_ai/status', AiControlStatus, self.on_status),
                            rospy.Subscriber('/sweeper_ai/events', AiEvent, self.on_event)]
        self.submit_proxy = rospy.ServiceProxy('/sweeper_ai/submit_text', SubmitAiText)
        self.cancel_proxy = rospy.ServiceProxy('/sweeper_ai/cancel_task', CancelAiTask)
        self.auth_proxy = rospy.ServiceProxy('/sweeper_ai/set_authorization', SetAiAuthorization)

    @staticmethod
    def document(message):
        return {key: getattr(message, key) for key in message.__slots__ if key != 'header'}

    def on_status(self, message):
        with self.lock:
            self.status, self.received = self.document(message), time.monotonic()

    def on_event(self, message):
        with self.lock:
            self.events.append(self.document(message))

    def snapshot(self):
        with self.lock:
            return {'ai': dict(self.status), 'connected': time.monotonic()-self.received < 5,
                    'events': list(self.events)}

    def submit(self, text):
        # A phone transcript is explicit user input, using the same entry as the
        # Qt text box. The robot's local microphone/ASR permission is unchanged.
        response = self.submit_proxy(self.token, 'MANUAL', text)
        if not response.accepted:
            raise ValueError(response.message)
        return response.request_id

    def enable_parse(self):
        response = self.auth_proxy(self.token, 'parse', True)
        if not response.accepted:
            raise ValueError(response.message)
        return response.message

    def cancel(self, request_id):
        response = self.cancel_proxy(self.token, request_id)
        if not response.accepted:
            raise ValueError(response.message)
        return response.message


class PhoneGateway:
    def __init__(self, robot, asr):
        self.robot, self.asr = robot, asr
        self.lock = threading.RLock()
        self.asr_lock = threading.Lock()
        self.jobs = {}
        self.asr_state = {'phase': 'COLD', 'error': ''}

    def warm_asr(self):
        self.asr_state = {'phase': 'LOADING', 'error': ''}
        try:
            with self.asr_lock:
                self.asr.start()
                self.asr.request('prepare_model', timeout=180.)
            self.asr_state = {'phase': 'READY', 'error': ''}
        except Exception as exc:
            self.asr_state = {'phase': 'ERROR', 'error': str(exc)}

    def status(self):
        data = self.robot.snapshot()
        data.pop('events', None)
        session_path = ROOT/'runtime/conbine_live/session.json'
        data['navigation'] = {}
        if session_path.exists():
            session = json.loads(session_path.read_text())
            data['navigation'] = {k: session.get(k) for k in ('map_id', 'chassis_enabled', 'mapping_mode')}
        data['max_audio_seconds'] = 30
        data['asr'] = dict(self.asr_state)
        return data

    def job(self, identity):
        with self.lock:
            if identity not in self.jobs:
                raise KeyError('找不到这条指令')
            job = self.jobs[identity]
            if job.get('request_id'):
                events = [e for e in self.robot.snapshot()['events'] if e['request_id'] == job['request_id']]
                for event in events:
                    if event['kind'] == 'PLAN':
                        try:
                            job['plan'] = json.loads(event['result_json'])
                        except (ValueError, KeyError):
                            pass
                    if event['kind'] == 'STEP':
                        job['state'] = 'EXECUTING'
                    if event['kind'] == 'FINAL':
                        job['state'] = event['state']
                        job['result'] = event['description']
                job['events'] = events[-80:]
            return json.loads(json.dumps({k: v for k, v in job.items() if k != 'digest'}))

    def submit(self, identity, content, is_audio):
        try:
            if str(uuid.UUID(identity)) != identity:
                raise ValueError()
        except (ValueError, TypeError, AttributeError):
            raise ValueError('无效的请求编号')
        digest = hashlib.sha256((b'audio:' if is_audio else b'text:')+content).hexdigest()
        with self.lock:
            if identity in self.jobs:
                if self.jobs[identity]['digest'] != digest:
                    raise ValueError('请求编号已用于另一条指令')
                return self.job(identity)
            if self.robot.snapshot()['ai'].get('task_active'):
                raise ValueError('上一条AI指令还在处理，请等待结果或取消')
            for previous in list(self.jobs):
                if self.job(previous)['state'] not in TERMINAL:
                    raise ValueError('上一段语音还在处理，请等待结果或取消')
            while len(self.jobs) >= 64:
                del self.jobs[next(iter(self.jobs))]
            self.jobs[identity] = {'id': identity, 'digest': digest,
                'state': 'TRANSCRIBING' if is_audio else 'SUBMITTING', 'transcript': '',
                'request_id': '', 'error': '', 'result': '', 'plan': {}, 'events': []}
        threading.Thread(target=self.process, args=(identity, content, is_audio), daemon=True).start()
        return self.job(identity)

    def process(self, identity, content, is_audio):
        try:
            if is_audio:
                pcm = decode_audio(content)
                with self.asr_lock:
                    self.asr.start()
                    result = self.asr.request('transcribe_pcm',
                        {'pcm_base64': base64.b64encode(pcm).decode()}, timeout=150.)
                text = result['transcript']
            else:
                text = content.decode('utf-8').strip()
                result = {}
            if not text or len(text) > 4000:
                raise ValueError('指令为空或超过4000字')
            with self.lock:
                job = self.jobs[identity]
                if job['state'] == 'CANCELLED':
                    return
                job.update(transcript=text, audio=result)
                job['request_id'] = self.robot.submit(text)
                job['state'] = 'PARSING'
        except Exception as exc:
            with self.lock:
                if self.jobs[identity]['state'] != 'CANCELLED':
                    self.jobs[identity].update(state='FAILED', error=str(exc))

    def cancel(self, identity):
        with self.lock:
            job = self.job(identity)
            if job['state'] in TERMINAL:
                return job
            if job['request_id']:
                self.robot.cancel(job['request_id'])
            else:
                self.jobs[identity]['state'] = 'CANCELLED'
            return self.job(identity)


def handler_class(gateway, access_key):
    class Handler(BaseHTTPRequestHandler):
        def setup(self):
            super().setup()
            self.connection.settimeout(20)

        def send(self, status, body, mime='application/json; charset=utf-8'):
            if not isinstance(body, bytes):
                body = json.dumps(body, ensure_ascii=False).encode()
            self.send_response(status)
            self.send_header('Content-Type', mime)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store' if self.path.startswith('/api/') else 'no-cache')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.send_header('Referrer-Policy', 'no-referrer')
            self.send_header('Permissions-Policy', 'microphone=(self), camera=()')
            self.send_header('Content-Security-Policy', "default-src 'self'; script-src 'self'; style-src 'self'; img-src 'self' data:; connect-src 'self'; object-src 'none'; frame-ancestors 'none'; base-uri 'self'")
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def authenticated(self):
            supplied = self.headers.get('Authorization', '')
            if not hmac.compare_digest(supplied, 'Bearer '+access_key):
                self.send(401, {'error': '请扫描电脑桌面的连接二维码，或输入连接码'})
                return False
            origin = self.headers.get('Origin')
            if origin and origin != 'https://'+self.headers.get('Host', ''):
                self.send(403, {'error': '请求来源不匹配'})
                return False
            return True

        def do_GET(self):
            path = urlsplit(self.path).path
            try:
                if path.startswith('/api/'):
                    if not self.authenticated():
                        return
                    if path == '/api/status':
                        return self.send(200, gateway.status())
                    if path.startswith('/api/jobs/'):
                        return self.send(200, gateway.job(path.split('/')[-1]))
                    return self.send(404, {'error': '无此接口'})
                static = {'/': ('index.html', 'text/html; charset=utf-8'),
                    '/app.js': ('app.js', 'text/javascript; charset=utf-8'),
                    '/app.css': ('app.css', 'text/css; charset=utf-8'),
                    '/sw.js': ('sw.js', 'text/javascript; charset=utf-8'),
                    '/manifest.webmanifest': ('manifest.webmanifest', 'application/manifest+json'),
                    '/icon-192.png': ('icon-192.png', 'image/png'),
                    '/icon-512.png': ('icon-512.png', 'image/png')}
                if path not in static:
                    return self.send(404, {'error': '找不到页面'})
                file, mime = static[path]
                self.send(200, (WEB/file).read_bytes(), mime)
            except KeyError as exc:
                self.send(404, {'error': str(exc)})
            except Exception as exc:
                self.send(503, {'error': str(exc)})

        def do_POST(self):
            if not self.authenticated():
                return
            try:
                size = int(self.headers.get('Content-Length', '0'))
                if not 0 < size <= MAX_UPLOAD:
                    return self.send(413, {'error': '请求为空或超过4MB'})
                body = self.rfile.read(size)
                if len(body) != size:
                    raise ValueError('上传未完成，请重新发送')
                path = urlsplit(self.path).path
                if path == '/api/audio':
                    value = gateway.submit(self.headers.get('X-Request-ID', ''), body, True)
                elif path == '/api/text':
                    data = json.loads(body)
                    value = gateway.submit(data['id'], data['text'].encode('utf-8'), False)
                elif path == '/api/cancel':
                    value = gateway.cancel(json.loads(body)['id'])
                elif path == '/api/enable-parse':
                    value = {'message': gateway.robot.enable_parse()}
                else:
                    return self.send(404, {'error': '无此接口'})
                self.send(200, value)
            except (ValueError, KeyError, TypeError, AttributeError) as exc:
                self.send(400, {'error': str(exc)})
            except Exception as exc:
                self.send(503, {'error': str(exc)})
    return Handler


def setup_handler(public):
    class SetupHandler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path == '/phone-ca.crt':
                body, mime = (STATE/'phone-ca.crt').read_bytes(), 'application/x-x509-ca-cert'
            elif self.path in ('/', '/index.html'):
                body = ('''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>手机语音导航 · 首次连接</title><body style="font:18px/1.7 sans-serif;max-width:600px;margin:40px auto;padding:20px">
<h1>手机语音导航</h1><p>首次连接只需配置一次本地证书。</p><ol>
<li><a href="/phone-ca.crt" download="phone-ca.crt">下载手机连接证书</a></li>
<li>在安卓设置搜索“安装证书”，选择“CA证书”，安装下载的 phone-ca.crt。</li>
<li>扫描电脑桌面“手机语音导航”文件夹里的连接二维码。</li>
<li>用Chrome打开后，菜单选择“添加到主屏幕”或“安装应用”。</li></ol>
<p>证书名称：Autolabor Phone Local CA</p><p style="overflow-wrap:anywhere">SHA-256：%s</p>
<p>应用地址：<a href="%s">%s</a>（连接码见电脑桌面说明）</p>
<p>录音在本机识别，不需要机器人自带麦克风。</p></body></html>''' %
                    (public['ca_sha256'], public['app_url'], public['app_url'])).encode()
                mime = 'text/html; charset=utf-8'
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header('Content-Type', mime)
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)
    return SetupHandler


def main():
    from mobile_voice_setup import prepare
    from sweeper_mcp.asr_client import AsrClient
    public = prepare(export_desktop=False)
    config = json.loads((ROOT/'config/mobile_voice.json').read_text())
    asr = AsrClient(config['asr_python'], str(ROOT/'src/sweeper_mcp/scripts/mobile_asr_worker.py'),
                    {'model': config['asr_model'], 'model_path': config['asr_checkpoint'],
                     'model_sha256': config['asr_sha256']})
    robot = ROSConnection()
    gateway = PhoneGateway(robot, asr)
    key = (STATE/'access.key').read_text().strip()
    https = ThreadingHTTPServer(('0.0.0.0', config['https_port']), handler_class(gateway, key))
    context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    context.minimum_version = ssl.TLSVersion.TLSv1_2
    context.load_cert_chain(str(STATE/'server.crt'), str(STATE/'server.key'))
    https.socket = context.wrap_socket(https.socket, server_side=True)
    bootstrap = ThreadingHTTPServer(('0.0.0.0', config['setup_port']), setup_handler(public))
    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    for server in (https, bootstrap):
        threading.Thread(target=server.serve_forever, daemon=True).start()
    threading.Thread(target=gateway.warm_asr, daemon=True).start()
    print(json.dumps({'event': 'ready', **public}), flush=True)
    try:
        while not stop.wait(1):
            if robot.rospy.is_shutdown():
                break
    finally:
        for server in (https, bootstrap):
            server.shutdown()
            server.server_close()
        asr.close()


if __name__ == '__main__':
    main()
