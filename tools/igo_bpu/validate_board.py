#!/usr/bin/env python3
"""Privately deploy the compiled IGO operator experiment and SDK-matched runtime."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import shlex
import subprocess

ROOT = Path(__file__).resolve().parents[2]
REFERENCE = '/map/robot_j6m_navigation_20260907/bpu_lab_20260905'
LIBRARIES = ('libdnn.so', 'libhbrt4.so', 'libhbucp.so', 'libhb_arm_rpc.so',
             'libhbtl.so', 'libhlog_wrapper.so', 'libperfetto_sdk.so')


def digest(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sdk', type=Path, required=True)
    parser.add_argument('--model', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    out = args.output.resolve(); out.mkdir(parents=True, exist_ok=True)
    deps = args.sdk.resolve()/'samples/ucp_tutorial/deps_aarch64/ucp'
    source = ROOT/'distribution/j6m_bpu_navigation/native/tensor_executor.cpp'
    build = ['g++', '-std=c++14', '-O3', '-Wall', '-Wextra', '-Werror', '-shared', '-fPIC',
             '-DJ6M_DNN_EXPECTED_VERSION="3.15.8_(4.11.11 HBRT)"', '-I'+str(deps/'include'),
             str(source), '-L'+str(deps/'lib'), '-ldnn', '-lhbucp', '-Wl,--allow-shlib-undefined',
             '-o', str(out/'tensor_executor.so')]
    with (out/'build.log').open('w') as log:
        subprocess.run(build, check=True, stdout=log, stderr=subprocess.STDOUT, timeout=60)
    ssh = ['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=5', 'root@192.168.10.100']
    def remote(cmd, **kw):
        return subprocess.run(ssh+[shlex.join(cmd)], check=True, timeout=60, **kw)
    board = remote(['mktemp', '-d', '/map/conbine_navigation/igo-bpu-probe-XXXXXXXX'],
                   capture_output=True, text=True).stdout.strip()
    assert re.fullmatch('/map/conbine_navigation/igo-bpu-probe-[A-Za-z0-9]+', board)
    remote(['mkdir', board+'/lib'])
    files = {board+'/lib/'+name: deps/'lib'/name for name in LIBRARIES}
    files.update({board+'/model.hbm': args.model, board+'/tensor_executor.so': out/'tensor_executor.so',
                  board+'/native_tensor.py': ROOT/'distribution/j6m_bpu_navigation/tools/native_tensor.py',
                  board+'/board_probe.py': ROOT/'tools/igo_bpu/board_probe.py'})
    manifest = {'board': board, 'files': {target: digest(p) for target, p in files.items()},
                'build_command': build, 'source_sha256': digest(source)}
    (out/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
    for target, p in files.items():
        subprocess.run(['scp', '-q', str(p), 'root@192.168.10.100:'+target], check=True, timeout=60)
    hashes = remote(['sha256sum', *files], capture_output=True, text=True).stdout
    actual = {line.split()[1]: line.split()[0] for line in hashes.splitlines()}
    assert actual == manifest['files'], 'Uploaded model/runtime differs'
    prefix = ['flock', '-n', REFERENCE+'/preview_worker.lock', 'env',
              'LD_LIBRARY_PATH='+board+'/lib:/usr/hobot/lib',
              'PYTHONPATH='+board+':'+REFERENCE+'/vendor/python311',
              'OPENBLAS_NUM_THREADS=1', 'OMP_NUM_THREADS=1', 'PYTHONDONTWRITEBYTECODE=1']
    tool = REFERENCE+'/vendor/runtime_4_9_2/bin/hrt_model_exec'
    with (out/'model_info.log').open('w') as log:
        remote(prefix+[tool, 'model_info', '--model_file', board+'/model.hbm'],
               stdout=log, stderr=subprocess.STDOUT)
    with (out/'native.log').open('w') as log:
        remote(prefix+['python3', board+'/board_probe.py', '--root', board],
               stdout=log, stderr=subprocess.STDOUT)
    subprocess.run(['scp', '-q', 'root@192.168.10.100:'+board+'/result.json', str(out)], check=True, timeout=30)
    with (out/'perf.log').open('w') as log:
        remote(prefix+[tool, 'perf', '--model_file', board+'/model.hbm', '--input_file', board+'/input.bin',
                       '--core_id', '1', '--thread_num', '1', '--frame_count', '100',
                       '--profile_path', board+'/profile'], stdout=log, stderr=subprocess.STDOUT)
    subprocess.run(['scp', '-qr', 'root@192.168.10.100:'+board+'/profile', str(out)], check=True, timeout=30)
    print('Operator probe results: '+str(out))


if __name__ == '__main__':
    main()
