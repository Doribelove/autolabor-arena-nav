#!/usr/bin/env python3
"""Whisper for uploaded PCM, with no ALSA or robot-control interfaces."""
import argparse
import base64
import hashlib
import json
from pathlib import Path
import sys
import threading
import time

from whisper_asr_worker import (_default_model_loader, _validate_model,
    _default_text_converter, WhisperAsrWorker)


class UploadRecognizer:
    _voiced_fraction = staticmethod(WhisperAsrWorker._voiced_fraction)

    def __init__(self, config):
        self.config = config
        self.model = None
        self.lock = threading.Lock()
        self.convert = None
        import webrtcvad
        self._vad_factory = lambda: webrtcvad.Vad(2)

    def prepare(self):
        if self.model is None:
            path = Path(self.config['model_path'])
            digest = hashlib.sha256()
            with path.open('rb') as stream:
                for chunk in iter(lambda: stream.read(1024*1024), b''):
                    digest.update(chunk)
            if digest.hexdigest() != self.config['model_sha256']:
                raise ValueError('本地 Whisper 权重校验不一致')
            import torch
            torch.set_num_threads(2)
            model = _default_model_loader(str(path))
            _validate_model(model, self.config['model'])
            self.convert = _default_text_converter()
            # Same startup warmup as the existing Qt Whisper worker; initialise
            # decoding on synthetic silence before receiving the first command.
            import numpy as np
            model.transcribe(np.zeros(8000, dtype=np.float32), language='zh', task='transcribe',
                fp16=True, verbose=False, condition_on_previous_text=False,
                temperature=0., without_timestamps=True)
            self.model = model

    def prepare_request(self):
        with self.lock:
            started = time.monotonic()
            self.prepare()
            return {'model_loaded': True, 'prepare_ms': (time.monotonic()-started)*1000.}

    def transcribe(self, params):
        pcm = base64.b64decode(params['pcm_base64'], validate=True)
        if len(pcm) % 2 or not 9600 <= len(pcm) <= 960000:
            raise ValueError('录音需要为 0.3～30 秒、16kHz 单声道 PCM')
        import numpy as np
        audio = np.frombuffer(pcm, dtype='<i2').astype(np.float32)/32768.
        rms = float(np.sqrt(np.mean(audio*audio)))
        if rms < .003:
            raise ValueError('录音声音太小或没有说话，请靠近手机重录')
        if WhisperAsrWorker._audio_rejection(self, pcm):
            raise ValueError('没有检测到清晰人声，请靠近手机重录')
        with self.lock:
            started = time.monotonic()
            self.prepare()
            output = self.model.transcribe(audio, language='zh', task='transcribe', fp16=True,
                verbose=False, condition_on_previous_text=False, temperature=0.,
                without_timestamps=True, initial_prompt='简体中文，无人清扫车导航指令')
            text = self.convert(str(output.get('text', '')).strip())
            reason = WhisperAsrWorker._transcript_rejection(output, text, rms,
                                                           '简体中文，无人清扫车导航指令')
            if reason:
                raise ValueError('没有识别到可靠语音，请重录：' + reason)
            return {'transcript': text, 'duration_s': len(audio)/16000.,
                    'asr_latency_ms': (time.monotonic()-started)*1000.}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--config-json', required=True)
    recognizer = UploadRecognizer(json.loads(parser.parse_args().config_json))
    output_lock = threading.Lock()

    def reply(request, operation):
        try:
            value = {'id': request.get('id'), 'ok': True, 'result': operation()}
        except Exception as exc:
            value = {'id': request.get('id'), 'ok': False,
                     'error': {'code': 'AUDIO_ERROR', 'message': str(exc)}}
        with output_lock:
            print(json.dumps(value, ensure_ascii=False), flush=True)

    for line in sys.stdin:
        try:
            request = json.loads(line)
            method = request.get('method')
            if method in ('transcribe_pcm', 'prepare_model'):
                threading.Thread(target=reply, args=(request,
                    (lambda request=request: recognizer.transcribe(request.get('params', {})))
                    if method == 'transcribe_pcm' else recognizer.prepare_request), daemon=True).start()
            elif method in ('status', 'heartbeat', 'shutdown'):
                reply(request, lambda: {'available': True, 'model_loaded': recognizer.model is not None,
                                       'recording': False, 'input': 'phone_upload'})
                if method == 'shutdown':
                    break
            else:
                raise ValueError('Unknown upload ASR method')
        except Exception as exc:
            print(str(exc), file=sys.stderr, flush=True)


if __name__ == '__main__':
    main()
