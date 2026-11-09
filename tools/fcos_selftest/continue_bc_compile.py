#!/usr/bin/env python3
"""If the bounded first trial times out, continue its saved quantized BC.

This waits for actual worker termination. It never restarts a live job because
an observer timed out, and it never recalibrates the saved quantized model.
"""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[2]
WORK=ROOT/'runtime/fcos_goal_20261108'


def main():
    original=WORK/'ptq_box64_resume';report=original/'process.json'
    print('Waiting for the actual bounded Box64 trial to finish',flush=True)
    while True:
        try:command=Path('/proc/1606473/cmdline').read_bytes()
        except FileNotFoundError:command=b''
        live=b'compile_optimized.py'in command and b'ptq_box64_resume/compile.yaml'in command
        if report.exists()and not live:break
        time.sleep(15)
    process=json.loads(report.read_text())
    if process['returncode']==0:
        print('Original trial completed; no duplicate compilation started',flush=True);return
    if process['returncode']!=124:raise RuntimeError('Original trial failed for a reason requiring inspection')
    bc=original/'build/fcos_selftest6_quantized_model.bc'
    if not bc.is_file():raise RuntimeError('No completed quantized BC to resume')
    output=WORK/'compile_bc_box64';output.mkdir(exist_ok=False)
    config=json.loads((original/'compile.yaml').read_text());config['model_parameters']['working_dir']=str(output/'build')
    (output/'compile.yaml').write_text(json.dumps(config,indent=2))
    record=dict(original_process=process,source_bc=str(bc),source_bc_sha256=hashlib.sha256(bc.read_bytes()).hexdigest(),
        reason='The initial 1200-second execution limit expired after producing the quantized BC. Continue compilation with 7200 seconds; do not repeat calibration.')
    (output/'resume.json').write_text(json.dumps(record,indent=2));print(record['reason'],flush=True)
    command=[sys.executable,str(ROOT/'tools/fcos_selftest/oe391_run.py'),'--engine','box64','--preload-mode','full','--timeout','7200',
        '--cwd',str(output),'--report',str(output/'process.json'),'--','-m','horizon_tc_ui.hb_compile',
        '--model',str(bc),'--config',str(output/'compile.yaml')]
    subprocess.run(command,check=True,cwd=ROOT)


if __name__=='__main__':main()
