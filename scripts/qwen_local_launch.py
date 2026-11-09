#!/usr/bin/env python3
"""Use the existing Qwen Python/CUDA environment, separate from ROS Python."""
import json
import os
from pathlib import Path

root = Path(__file__).resolve().parents[1]
config_file = Path(os.environ.get('SWEEPER_QWEN_CONFIG', str(root/'config/qwen_local.json')))
config = json.loads(config_file.read_text())
env = dict(os.environ)
for name in ('PYTHONPATH', 'PYTHONHOME', 'VIRTUAL_ENV', 'LD_PRELOAD', 'DEEPSEEK_API_KEY',
             'SWEEPER_AI_SESSION_TOKEN', 'SWEEPER_MCP_CONTROL_TOKEN'):
    env.pop(name, None)
env.update(PYTHONDONTWRITEBYTECODE='1', PYTHONNOUSERSITE='1',
           HF_HUB_OFFLINE='1', TRANSFORMERS_OFFLINE='1',
           OPENBLAS_NUM_THREADS='2', OMP_NUM_THREADS='2',
           LD_LIBRARY_PATH=config['python_library']+':/usr/local/cuda-11.4/lib64:/usr/lib/aarch64-linux-gnu')
os.execve(config['python'], [config['python'], '-u', str(root/'scripts/qwen_local_server.py'),
                            '--config', str(config_file)], env)
