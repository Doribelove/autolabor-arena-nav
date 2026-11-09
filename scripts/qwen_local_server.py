#!/usr/bin/env python3
"""Local, text-only Qwen planner. Reuses installed weights without downloading."""
import argparse
import json
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', required=True)
    args = parser.parse_args()
    with open(args.config) as stream:
        config = json.load(stream)
    state = {'ready': False, 'model': config['model'], 'error': ''}
    lock = threading.Lock()
    model = tokenizer = torch = None

    class Handler(BaseHTTPRequestHandler):
        def reply(self, code, value):
            body = json.dumps(value, ensure_ascii=False).encode('utf-8')
            self.send_response(code)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_GET(self):
            if self.path == '/health':
                self.reply(200 if state['ready'] else 503, dict(state))
            elif self.path == '/v1/models':
                self.reply(200, {'object': 'list', 'data': [
                    {'id': config['model'], 'object': 'model', 'owned_by': 'local'}]})
            else:
                self.reply(404, {'error': 'Unknown endpoint'})

        def do_POST(self):
            if self.path != '/v1/chat/completions':
                return self.reply(404, {'error': 'Unknown endpoint'})
            if not state['ready']:
                return self.reply(503, dict(state))
            try:
                size = int(self.headers.get('Content-Length', '0'))
                if not 0 < size <= 262144:
                    raise ValueError('Invalid request size')
                request = json.loads(self.rfile.read(size))
                if request.get('model') != config['model']:
                    raise ValueError('Unknown local model')
                # The endpoint only serves the navigation's fixed plan contract.
                choice = request.get('tool_choice', {}).get('function', {}).get('name')
                functions = [t['function'] for t in request.get('tools', [])]
                if choice != 'submit_plan' or len(functions) != 1 or functions[0]['name'] != choice:
                    raise ValueError('Expected forced submit_plan tool')
                messages = [dict(m) for m in request['messages']]
                contract = ('\n只输出一个JSON对象，作为submit_plan的参数。不要Markdown、推理过程或工具标签。'
                            '正常计划answer为空字符串，description简短；待补充时steps为空，answer只问缺项。'
                            'JSON Schema: ' + json.dumps(functions[0]['parameters'], ensure_ascii=False,
                                                        separators=(',', ':')))
                messages[0]['content'] += contract
                with lock, torch.inference_mode():
                    started = time.monotonic()
                    prompt = tokenizer.apply_chat_template(messages, tokenize=False, add_generation_prompt=True)
                    inputs = tokenizer(prompt, return_tensors='pt').to('cuda')
                    count = inputs['input_ids'].shape[1]
                    if count > config['max_input_tokens']:
                        raise ValueError('Instruction context exceeds local model input limit')
                    result = model.generate(**inputs, max_new_tokens=config['max_new_tokens'],
                                            do_sample=False, use_cache=True)
                    generated = result[0, count:]
                    raw = tokenizer.decode(generated, skip_special_tokens=True).strip()
                    elapsed = time.monotonic() - started
                # AgentRunner parses and validates every tool and its arguments;
                # raw malformed JSON is retained for its existing format retry.
                message = {'role': 'assistant', 'content': None, 'tool_calls': [{
                    'id': 'plan-' + uuid.uuid4().hex, 'type': 'function',
                    'function': {'name': 'submit_plan', 'arguments': raw}}]}
                usage = {'prompt_tokens': count, 'completion_tokens': len(generated),
                         'total_tokens': count + len(generated)}
                print(json.dumps({'event': 'inference', 'seconds': elapsed, **usage}), flush=True)
                self.reply(200, {'id': 'local-' + uuid.uuid4().hex, 'object': 'chat.completion',
                                'model': config['model'], 'usage': usage,
                                'choices': [{'index': 0, 'message': message,
                                             'finish_reason': 'length' if len(generated) >= config['max_new_tokens'] else 'tool_calls'}]})
            except (ValueError, KeyError, TypeError) as exc:
                self.reply(400, {'error': str(exc)})
            except Exception as exc:
                print('Inference error: ' + repr(exc), flush=True)
                self.reply(500, {'error': str(exc)})

    server = ThreadingHTTPServer(('127.0.0.1', config['port']), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        import torch as torch_module
        from transformers import AutoTokenizer, Qwen3VLConfig, Qwen3VLForConditionalGeneration
        torch = torch_module
        torch.set_num_threads(2)
        torch.backends.cuda.enable_flash_sdp(False)
        torch.backends.cuda.enable_mem_efficient_sdp(False)
        started = time.monotonic()
        directory = config['model_directory']
        tokenizer = AutoTokenizer.from_pretrained(directory, local_files_only=True, trust_remote_code=False)
        model_config = Qwen3VLConfig.from_pretrained(directory, local_files_only=True)
        for part in (model_config, model_config.text_config, model_config.vision_config):
            part._attn_implementation = 'eager'
        model = Qwen3VLForConditionalGeneration.from_pretrained(
            directory, config=model_config, torch_dtype=torch.float16, attn_implementation='eager',
            local_files_only=True, trust_remote_code=False, use_safetensors=True).eval().to('cuda')
        torch.cuda.synchronize()
        state.update(ready=True, load_seconds=time.monotonic()-started,
                     torch_version=torch.__version__, device='cuda', dtype='float16', input='text')
        print(json.dumps(state), flush=True)
        threading.Event().wait()
    except Exception as exc:
        state['error'] = str(exc)
        raise
    finally:
        server.shutdown()


if __name__ == '__main__':
    main()
