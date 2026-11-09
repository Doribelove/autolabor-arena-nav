#!/usr/bin/env python3
"""Start/stop the optional phone gateway without restarting navigation."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time

ROOT = Path(__file__).resolve().parents[1]
UNIT = 'autolabor-mobile-voice.service'


def processes(script):
    found = []
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit():
            continue
        try:
            args = (proc/'cmdline').read_bytes().split(b'\0')
            if str(script).encode() in args:
                env = dict(item.split(b'=', 1) for item in (proc/'environ').read_bytes().split(b'\0') if b'=' in item)
                if env.get(b'ROS_MASTER_URI') == b'http://192.168.10.100:11583':
                    found.append((int(proc.name), env))
        except (OSError, ValueError):
            pass
    return found


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('action', choices=['start', 'stop', 'restart', 'status', 'run'])
    action = parser.parse_args().action
    server = ROOT/'scripts/mobile_voice_server.py'
    if action == 'run':
        candidates = processes(ROOT/'src/sweeper_mcp/scripts/sweeper_ai_node.py')
        if len(candidates) != 1:
            raise RuntimeError('请先启动完整导航和本地 Qwen AI 节点')
        env = dict(os.environ)
        source = candidates[0][1]
        for name in ('ROS_MASTER_URI', 'ROS_IP', 'ROS_HOME', 'ROS_LOG_DIR', 'PYTHONPATH',
                     'CMAKE_PREFIX_PATH', 'ROS_PACKAGE_PATH', 'LD_LIBRARY_PATH', 'PATH', 'SWEEPER_AI_SESSION_TOKEN'):
            if name.encode() in source:
                env[name] = source[name.encode()].decode()
        env.pop('ROS_HOSTNAME', None)
        os.execve('/usr/bin/python3', ['/usr/bin/python3', '-u', str(server)], env)
    if action in ('stop', 'restart'):
        subprocess.run(['systemctl', '--user', 'stop', UNIT], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        for pid, _ in processes(server):
            os.kill(pid, signal.SIGTERM)
        deadline = time.monotonic()+15
        while processes(server) and time.monotonic() < deadline:
            time.sleep(.2)
        if processes(server):
            raise RuntimeError('手机接口仍在正常退出，请稍后再试')
    if action in ('start', 'restart'):
        from mobile_voice_setup import prepare
        public = prepare()
        if not processes(server):
            subprocess.run(['systemd-run', '--user', '--unit='+UNIT, '--collect',
                '--property=PartOf=autolabor-conbine-live.service',
                '--property=WorkingDirectory='+str(ROOT),
                '--property=StandardOutput=append:'+str(ROOT/'runtime/mobile_voice/server.log'),
                '--property=StandardError=append:'+str(ROOT/'runtime/mobile_voice/server.log'),
                '/usr/bin/python3', str(Path(__file__).resolve()), 'run'], check=True)
        print(json.dumps(public, ensure_ascii=False, indent=2))
    elif action == 'status':
        print(json.dumps({'running': bool(processes(server)),
            'connection': json.loads((ROOT/'runtime/mobile_voice/connection.json').read_text())
            if (ROOT/'runtime/mobile_voice/connection.json').exists() else {}}, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
