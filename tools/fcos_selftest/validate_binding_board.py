#!/usr/bin/env python3
"""Compare the generic metadata binding against the existing FCOS resident.

Uses saved calibration-session images and the unchanged official COCO80 HBM.
Builds/copies only into fresh private directories; no services are restarted.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import shlex
import subprocess
import sys

import cv2
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'distribution/j6m_bpu_navigation'))
from surround.fcos_image import prepare_rgb
REFERENCE='/map/robot_j6m_navigation_20260907/bpu_lab_20260905'
LIBS=['libdnn.so','libhbrt4.so','libhbucp.so','libhb_arm_rpc.so','libhbtl.so','libhlog_wrapper.so','libperfetto_sdk.so']


def digest(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    p=argparse.ArgumentParser();p.add_argument('--sdk',type=Path,required=True);p.add_argument('--output',type=Path,required=True);args=p.parse_args()
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False);deps=args.sdk.resolve()/'samples/ucp_tutorial/deps_aarch64/ucp'
    source=ROOT/'distribution/j6m_bpu_navigation/native/tensor_executor.cpp'
    source_hash=digest(source)
    header_hash=digest(source.parent/'dequantize_row.h')
    command=['g++','-std=c++14','-O3','-Wall','-Wextra','-Werror','-shared','-fPIC',
        '-DJ6M_DNN_EXPECTED_VERSION="3.15.8_(4.11.11 HBRT)"','-I'+str(deps/'include'),str(source),
        '-L'+str(deps/'lib'),'-ldnn','-lhbucp','-Wl,--allow-shlib-undefined','-o',str(out/'tensor_executor.so')]
    with (out/'build.log').open('w')as f:subprocess.run(command,check=True,stdout=f,stderr=subprocess.STDOUT,timeout=90)
    ssh=['ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=5','root@192.168.10.100']
    def remote(argv,**kw):return subprocess.run(ssh+[shlex.join(list(map(str,argv)))],check=True,timeout=120,**kw)
    board=remote(['mktemp','-d','/map/conbine_navigation/fcos-binding-XXXXXXXX'],capture_output=True,text=True).stdout.strip()
    if not re.fullmatch('/map/conbine_navigation/fcos-binding-[A-Za-z0-9]+',board):raise ValueError('Unexpected private directory')
    remote(['mkdir',board+'/lib'])
    inventory=ROOT/'runtime/fcos_goal_20261108/vehicle_review/inventory.json';rows=json.loads(inventory.read_text())['images']
    images=[r for r in rows if r['session']=='outdoor_leaf'and '_0000_'in r['file_name']]
    if len(images)!=4:raise ValueError('Missing synchronized saved views')
    model=REFERENCE+'/models/fcos_nash_m/model.hbm';model_sha='1daacc7dfde181b65872c47f4fe5db84fd31f19d3ad56aa1fa1d902bb5ffd7fa'
    converted=[]
    for row in images:
        image_path=inventory.parent/row['file_name']
        if digest(image_path)!=row['sha256']:raise ValueError('Saved JPEG changed')
        payload,geometry=prepare_rgb(cv2.imread(str(image_path)))
        path=out/(Path(row['file_name']).stem+'.nv12');path.write_bytes(payload)
        converted.append(dict(file_name=path.name,sha256=digest(path),camera=row['camera'],
            source_jpeg=row['file_name'],source_sha256=row['sha256'],geometry=geometry))
    blank,_=prepare_rgb(np.zeros((540,960,3),np.uint8));(out/'blank.nv12').write_bytes(blank)
    job=dict(reference=REFERENCE,model=model,model_name='fcos_efficientnetb3_mscoco',model_sha256=model_sha,images=converted)
    (out/'job.json').write_text(json.dumps(job,indent=2))
    files={board+'/lib/'+name:deps/'lib'/name for name in LIBS}
    files.update({board+'/tensor_executor.so':out/'tensor_executor.so',board+'/job.json':out/'job.json',
        board+'/blank.nv12':out/'blank.nv12',
        board+'/native_tensor.py':ROOT/'distribution/j6m_bpu_navigation/tools/native_tensor.py',
        board+'/fcos_tensor.py':ROOT/'distribution/j6m_bpu_navigation/surround/fcos_tensor.py',
        board+'/fcos_image.py':ROOT/'distribution/j6m_bpu_navigation/surround/fcos_image.py',
        board+'/probe.py':ROOT/'tools/fcos_selftest/fcos_binding_board_worker.py'})
    for name in ['resident_fcos.py','decode_fcos_demo.py','live_protocol.py']:
        files[board+'/'+name]=ROOT/'experiments/j6m_bpu_20260905/tools'/name
    files.update({board+'/'+r['file_name']:out/r['file_name']for r in converted})
    manifest=dict(board=board,files={dst:digest(src)for dst,src in files.items()},build_command=command,source_sha256=source_hash,
        dequantize_header_sha256=header_hash)
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2))
    for dst,src in files.items():subprocess.run(['scp','-q',str(src),'root@192.168.10.100:'+dst],check=True,timeout=60)
    checks=remote(['sha256sum',*files.keys()],capture_output=True,text=True).stdout
    actual={line.split()[1]:line.split()[0]for line in checks.splitlines()}
    if actual!=manifest['files']:raise ValueError('Upload checksum mismatch')
    for mode in ['legacy','generic']:
        libpath=(REFERENCE+'/vendor/runtime_4_9_2/lib'if mode=='legacy'else board+'/lib')+':/usr/hobot/lib'
        prefix=['flock','-n',REFERENCE+'/preview_worker.lock','env','LD_LIBRARY_PATH='+libpath,
            'PYTHONPATH='+board+':'+REFERENCE+'/vendor/python311','OPENBLAS_NUM_THREADS=1','OMP_NUM_THREADS=1','PYTHONDONTWRITEBYTECODE=1']
        with (out/(mode+'.log')).open('w')as f:remote(prefix+['python3',board+'/probe.py','--root',board,'--mode',mode],stdout=f,stderr=subprocess.STDOUT)
        for suffix in ['_outputs.npz','_report.json']:
            subprocess.run(['scp','-q','root@192.168.10.100:'+board+'/'+mode+suffix,str(out)],check=True,timeout=60)
    first=np.load(out/'legacy_outputs.npz');second=np.load(out/'generic_outputs.npz')
    if set(first.files)!=set(second.files):raise ValueError('Tensor set differs')
    differences={}
    for name in first.files:
        np.testing.assert_allclose(first[name],second[name],rtol=1e-6,atol=1e-5);differences[name]=float(np.max(np.abs(first[name]-second[name])))
    report=dict(passed=True,compared_tensors=len(differences),max_abs=max(differences.values()),differences=differences,
        scope='Official COCO80 baseline only. Generic six-class binding still requires the real six-class HBM.')
    (out/'comparison.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)


if __name__=='__main__':main()
