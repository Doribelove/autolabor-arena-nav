#!/usr/bin/env python3
"""Compare an actual quantized GAP tap and original logits on64train inputs."""
import argparse
import fcntl
import hashlib
import json
from pathlib import Path
import shlex
import subprocess
import sys
import time

import numpy as np

ROOT=Path(__file__).resolve().parents[2]
WORK=ROOT/'runtime/fcos_goal_20261108'


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def worker(root):
    from native_tensor import TensorEngine
    job=json.loads((root/'job.json').read_bytes());d=job['deployment'];features=[];logits=[];timings=[];size=224
    with TensorEngine(d['library'],root/'model.hbm',d['model_name'],d['model_sha256'])as engine:
        metadata=engine.metadata
        if len(metadata['inputs'])!=2 or len(metadata['outputs'])!=2:raise ValueError('Actual feature-tap IO count differs')
        feature_indices=[i for i,s in enumerate(metadata['outputs'])if np.prod(s['shape'])==384]
        logit_indices=[i for i,s in enumerate(metadata['outputs'])if np.prod(s['shape'])==6]
        if len(feature_indices)!=1 or len(logit_indices)!=1:raise ValueError('Actual GAP/logit identity ambiguous')
        for row in job['rows']:
            payload=sys.stdin.buffer.read(size*size*3//2)
            if hashlib.sha256(payload).hexdigest()!=row['nv12_sha256']:raise ValueError('Actual train input changed')
            raw=np.frombuffer(payload,np.uint8);inputs=[]
            for spec in metadata['inputs']:
                if spec['shape']==[1,size,size,1]and spec['type']==3:inputs.append(raw[:size*size].reshape(spec['shape']))
                elif spec['shape']==[1,size//2,size//2,2]and spec['type']==3:inputs.append(raw[size*size:].reshape(spec['shape']))
                else:raise ValueError('Actual ROI NV12 contract differs')
            if not features:
                for _ in range(5):engine.infer(inputs)
            values,timing=engine.infer(inputs)
            feature=values[feature_indices[0]].reshape(384);output=values[logit_indices[0]].reshape(6)
            if not np.isfinite(feature).all()or not np.isfinite(output).all():raise ValueError('Nonfinite actual tap tensors')
            features.append(feature);logits.append(output);timings.append(timing)
        if sys.stdin.buffer.read(1):raise ValueError('Trailing calibration input bytes')
    np.savez_compressed(root/'outputs.npz',features=np.stack(features),logits=np.stack(logits))
    (root/'result.json').write_text(json.dumps(dict(metadata=metadata,model_sha256=d['model_sha256'],timings=timings,
        outputs_sha256=sha(root/'outputs.npz')),indent=2))


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--worker',type=Path);parser.add_argument('--output',type=Path);args=parser.parse_args()
    if args.worker:return worker(args.worker)
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False);started=time.monotonic()
    job=WORK/'compile_six_feature_tap';cal=WORK/'six_output_bias_calibration'
    state=dict(status='waiting_actual_feature_tap_compiler',steps=[],scope='Original64train inputs only, actual GAP/logit decomposition. No validation/test fitting, production, ROS, sensors or motion.')
    def save(stage):
        state.update(status=stage,elapsed_s=time.monotonic()-started);(out/'controller.json').write_text(json.dumps(state,indent=2))
    def run(stage,command,**kwargs):
        save(stage)
        with(out/(stage+'.log')).open('wb')as log:
            process=subprocess.Popen(list(map(str,command)),cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,**kwargs)
            state['active_child']=dict(pid=process.pid,command=list(map(str,command)));save(stage);code=process.wait()
        state['steps'].append(dict(stage=stage,pid=process.pid,returncode=code));state.pop('active_child',None)
        if code:raise RuntimeError(stage+' returned '+str(code))
    try:
        while True:
            raw=subprocess.check_output(['systemctl','--user','show','autolabor-fcos-six-feature-tap-compile.service','-p','MainPID','-p','ActiveState','-p','ExecMainStatus'],text=True)
            current=dict(line.split('=',1)for line in raw.splitlines());state['observed_compile_unit']=current;save('waiting_actual_feature_tap_compiler')
            if current['ActiveState']not in ['active','activating','deactivating']:break
            if current['MainPID']=='0'or not(Path('/proc')/current['MainPID']).exists():raise ValueError('Feature-tap compiler lacks live process')
            time.sleep(10)
        completion=json.loads((job/'process.json').read_bytes());model=job/'build/fcos_six_feature_tap.hbm'
        if completion['returncode']!=0 or not model.is_file()or not model.stat().st_size:raise RuntimeError('No actual completed feature-tap HBM')
        run('inspect_hbm',[sys.executable,ROOT/'tools/fcos_selftest/oe391_run.py','--engine','box64','--preload-mode','minimal','--timeout','180',
            '--cwd',job,'--report',job/'inspect_process.json','--',ROOT/'tools/fcos_selftest/inspect_hbm.py','--model',model,'--output',job/'model_info.json'])
        info=json.loads((job/'model_info.json').read_bytes());graph=info['graphs'][0]
        if info['march']!='nash-m'or len(info['graphs'])!=1 or len(graph['outputs'])!=2:raise ValueError('Actual tap HBM metadata differs')
        calibration=json.loads((cal/'calibration.json').read_bytes());pairs=json.loads((cal/'job.json').read_bytes())
        if calibration['samples']!=64 or sha(cal/'job.json')!=calibration['calibration_job_sha256']or any(r['split']!='train'for r in pairs['calibration']):
            raise ValueError('Expected actual64 original train-only paired-input proof')
        runtime=json.loads((WORK/'binding_optimized2/manifest.json').read_bytes());library=runtime['board']+'/tensor_executor.so'
        deployment=dict(library=library,model_name=graph['name'],model_sha256=sha(model))
        (out/'job.json').write_text(json.dumps(dict(deployment=deployment,rows=pairs['calibration']),indent=2))
        ssh=['ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=5','root@192.168.10.100']
        with(WORK/'offline_board_validation.lock').open('a')as lock:
            save('waiting_other_offline_measurement');fcntl.flock(lock,fcntl.LOCK_EX)
            remote_hash=subprocess.check_output(ssh+['sha256sum '+shlex.quote(library)],text=True).split()[0]
            if remote_hash!=runtime['files'][library]:raise ValueError('Pinned actual tensor executor changed')
            board=subprocess.check_output(ssh+['mktemp -d /map/conbine_navigation/fcos-six-tap-XXXXXXXX'],text=True).strip()
            if not board.startswith('/map/conbine_navigation/fcos-six-tap-'):raise ValueError('Unexpected private tap directory')
            state['board_directory']=board
            for path,name in [(model,'model.hbm'),(out/'job.json','job.json'),(Path(__file__),'worker.py'),
                (ROOT/'distribution/j6m_bpu_navigation/tools/native_tensor.py','native_tensor.py')]:
                subprocess.run(['scp','-q',str(path),'root@192.168.10.100:'+board+'/'+name],check=True,timeout=120)
            command=['env','LD_LIBRARY_PATH='+runtime['board']+'/lib:/usr/hobot/lib',
                'PYTHONPATH='+board+':/map/robot_j6m_navigation_20260907/bpu_lab_20260905/vendor/python311',
                'OPENBLAS_NUM_THREADS=1','OMP_NUM_THREADS=1','python3',board+'/worker.py','--worker',board]
            with(cal/'inputs.nv12').open('rb')as stream:run('actual64_train_feature_tap',ssh+[shlex.join(command)],stdin=stream)
            for name in ['result.json','outputs.npz']:
                subprocess.run(['scp','-q','root@192.168.10.100:'+board+'/'+name,str(out/name)],check=True,timeout=120)
        measured=json.loads((out/'result.json').read_bytes());actual=np.load(out/'outputs.npz')
        if sha(out/'outputs.npz')!=measured['outputs_sha256']or measured['model_sha256']!=sha(model):raise ValueError('Actual tap result identity differs')
        original=json.loads((cal/'measured.json').read_bytes());reference=np.asarray([r['means'][0]for r in original['rows']])
        logits=actual['logits'];delta=logits-reference
        control=dict(original_model_sha256=calibration['model_sha256'],actual_tap_model_sha256=sha(model),
            maximum_abs_logit_difference=float(np.max(np.abs(delta))),rmse=float(np.sqrt(np.mean(delta**2))),
            argmax_agreement=float(np.mean(logits.argmax(1)==reference.argmax(1))),actual_device_counts=graph['device_counts'])
        (out/'original_logits_control.json').write_text(json.dumps(control,indent=2))
        if control['maximum_abs_logit_difference']>1e-4:
            raise ValueError('Tapped model changed original BPU logits; do not use features as an exact original-model cache')
        import torch
        from load_six_residual import load_folded_refiner
        torch.set_num_threads(2);torch.backends.cudnn.allow_tf32=False;torch.backends.cuda.matmul.allow_tf32=False
        network,_=load_folded_refiner(WORK/'ptq_six_residual/export/full_float_model.pt');network.cuda().eval()
        float_features=[];float_logits=[]
        with torch.no_grad():
            for row in pairs['calibration']:
                if sha(row['file'])!=row['tensor_sha256']:raise ValueError('Original train tensor changed')
                value=torch.from_numpy(np.load(row['file'])).cuda();feature=network.pool(network.backbone(value)[-1])
                float_features.append(feature.flatten().cpu().numpy());float_logits.append(network.classifier(feature).flatten().cpu().numpy())
            replay=network.classifier(torch.from_numpy(actual['features']).cuda()[:,:,None,None]).flatten(1).cpu().numpy()
        floating=np.stack(float_logits);expected=np.asarray([r['float_means'][0]for r in pairs['calibration']])
        np.testing.assert_allclose(floating,expected,rtol=1e-5,atol=1e-5)
        np.savez_compressed(out/'float_decomposition.npz',features=np.stack(float_features),logits=floating,head_on_bpu_features=replay)
        def summary(value):return dict(rmse=float(np.sqrt(np.mean(value**2))),per_class_rmse=np.sqrt(np.mean(value**2,axis=0)).tolist())
        result=dict(status='actual_feature_tap_control_passed',images=64,control=control,
            total_logit_error=summary(logits-floating),backbone_induced_logit_error=summary(replay-floating),
            head_quantization_logit_error=summary(logits-replay),source_sha256=sha(__file__),
            actual_outputs_sha256=sha(out/'outputs.npz'),float_decomposition_sha256=sha(out/'float_decomposition.npz'),
            note='Component errors are correlated; their RMSE values are not additive. This64train diagnosis is not classification accuracy, a validation fit or vehicle acceptance.')
        (out/'comparison.json').write_text(json.dumps(result,indent=2));state['result']=result;save('completed_actual64_train_decomposition')
        print(json.dumps(result),flush=True)
    except Exception as error:
        state['error']=repr(error);save('failed');raise
    finally:(out/'source.py').write_bytes(Path(__file__).read_bytes())


if __name__=='__main__':main()
