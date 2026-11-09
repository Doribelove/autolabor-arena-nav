#!/usr/bin/env python3
"""Test bias-only storage copies after PTQ on the real classification tower."""
import argparse
import copy
import fcntl
import hashlib
import json
from pathlib import Path
import shlex
import subprocess
import sys
import time

import numpy as np
import onnx

ROOT=Path(__file__).resolve().parents[2]
WORK=ROOT/'runtime/fcos_goal_20261108'


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False);started=time.monotonic();state=dict(status='preparing_post_ptq_bias_copies')
    def save(stage):state.update(status=stage,elapsed_s=time.monotonic()-started);(out/'controller.json').write_text(json.dumps(state,indent=2))
    def run(stage,command,**kwargs):
        save(stage)
        with(out/(stage+'.log')).open('wb')as log:
            process=subprocess.Popen(list(map(str,command)),cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,**kwargs)
            state['active_child']=dict(pid=process.pid,command=list(map(str,command)));save(stage);code=process.wait()
        state.pop('active_child',None)
        if code:raise RuntimeError(stage+' returned '+str(code))
    try:
        parent=WORK/'classification_tower_probe';original_path=parent/'shared/build/fcos_cls_tower_ptq_model.onnx'
        old=json.loads((parent/'controller.json').read_bytes())
        if old['status']!='complete':raise ValueError('Actual full-tower shared/unshared experiment required')
        original=onnx.load(str(original_path));model=copy.deepcopy(original);parameters={v.name:v for v in model.graph.initializer};uses={}
        for i,node in enumerate(model.graph.node):
            if node.op_type=='Conv'and len(node.input)>2 and node.input[2]in parameters:uses.setdefault(node.input[2],[]).append(i)
        clones=[]
        for name,consumers in uses.items():
            for j,index in enumerate(consumers[1:],1):
                value=copy.deepcopy(parameters[name]);value.name=name+'__private_bias_'+str(j);model.graph.initializer.append(value)
                model.graph.node[index].input[2]=value.name
                clones.append(dict(source=name,copy=value.name,consumer=model.graph.node[index].name))
        if not clones:raise ValueError('No directly shared convolution biases found')
        inverse={v['copy']:v['source']for v in clones}
        for a,b in zip(original.graph.node,model.graph.node):
            restored=copy.deepcopy(b)
            for i,name in enumerate(restored.input):restored.input[i]=inverse.get(name,name)
            if a.SerializeToString()!=restored.SerializeToString():raise ValueError('Non-bias computation changed')
        for a,b in zip(original.graph.initializer,model.graph.initializer):
            if a.SerializeToString()!=b.SerializeToString():raise ValueError('Original calibrated weight/threshold bytes changed')
        graph=out/'post_ptq_bias_copies.onnx';onnx.save(model,str(graph))
        verification=dict(passed=True,output_sha256=sha(graph),source_ptq_sha256=sha(original_path),copied_bias_uses=clones,
            existing_nodes_weights_and_calibration_unchanged=True,scope='Post-PTQ constant bias storage only. No calibration rerun, weight fitting, labels or final tests. Actual same-input BPU output comparison still required.')
        (out/'verification.json').write_text(json.dumps(verification,indent=2))
        config=json.loads((parent/'shared/compile.yaml').read_bytes());config['model_parameters']['working_dir']=str(out/'build')
        (out/'compile.yaml').write_text(json.dumps(config,indent=2))
        run('compile_existing_quantized_model',[sys.executable,ROOT/'tools/fcos_selftest/oe391_run.py','--engine','box64','--preload-mode','full',
            '--timeout','7200','--cwd',out,'--report',out/'process.json','--',ROOT/'tools/fcos_selftest/compile_saved_ptq.py',
            '--config',out/'compile.yaml','--ptq',graph,'--verification',out/'verification.json'])
        model_path=out/'build/fcos_cls_tower.hbm'
        if not model_path.is_file()or not model_path.stat().st_size:raise RuntimeError('No actual post-PTQ probe HBM')
        lineage=json.loads((parent/'lineage.json').read_bytes())
        if sha(parent/'inputs.npz')!=lineage['inputs_sha256']or sha(parent/'float_outputs.npz')!=lineage['expected_sha256']:
            raise ValueError('Original actual train feature cases changed')
        saved=np.load(parent/'inputs.npz');stream_path=out/'inputs.f32';records={};cases=['zero','train_00','train_08','train_48']
        with stream_path.open('wb')as stream:
            for case in cases:
                for stride in[8,16,32,64,128]:
                    key=case+'_fpn_s'+str(stride);value=saved[key];payload=value.tobytes();stream.write(payload)
                    records[key]=dict(shape=list(value.shape),bytes=len(payload),sha256=hashlib.sha256(payload).hexdigest())
        runtime=json.loads((WORK/'binding_optimized2/manifest.json').read_bytes());library=runtime['board']+'/tensor_executor.so'
        job=dict(library=library,model_sha256=sha(model_path),input_transport='stdin_stream',stream=records,cases=cases,inputs_sha256=lineage['inputs_sha256'])
        (out/'job.json').write_text(json.dumps(job,indent=2));ssh=['ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=5','root@192.168.10.100']
        with(WORK/'offline_board_validation.lock').open('a')as lock:
            save('waiting_actual_board');fcntl.flock(lock,fcntl.LOCK_EX)
            if subprocess.check_output(ssh+['sha256sum '+shlex.quote(library)],text=True).split()[0]!=runtime['files'][library]:raise ValueError('Pinned executor changed')
            board=subprocess.check_output(ssh+['mktemp -d /tmp/fcos-ptq-bias-XXXXXXXX'],text=True).strip()
            if not board.startswith('/tmp/fcos-ptq-bias-'):raise ValueError('Unexpected private temporary path')
            for path,name in[(model_path,'model.hbm'),(out/'job.json','job.json'),
                (ROOT/'tools/fcos_selftest/probe_fcos_classification_tower.py','worker.py'),(ROOT/'distribution/j6m_bpu_navigation/tools/native_tensor.py','native_tensor.py')]:
                subprocess.run(['scp','-q',str(path),'root@192.168.10.100:'+board+'/'+name],check=True,timeout=120)
            command=['env','LD_LIBRARY_PATH='+runtime['board']+'/lib:/usr/hobot/lib',
                'PYTHONPATH='+board+':/map/robot_j6m_navigation_20260907/bpu_lab_20260905/vendor/python311',
                'OPENBLAS_NUM_THREADS=1','OMP_NUM_THREADS=1','python3',board+'/worker.py','--worker',board]
            with stream_path.open('rb')as stream:run('actual_same_train_cases',ssh+[shlex.join(command)],stdin=stream)
            for name in['result.json','outputs.npz']:
                subprocess.run(['scp','-q','root@192.168.10.100:'+board+'/'+name,str(out/name)],check=True,timeout=120)
        measured=json.loads((out/'result.json').read_bytes())
        if sha(out/'outputs.npz')!=measured['outputs_sha256']:raise ValueError('Actual output transfer mismatch')
        target=np.load(parent/'float_outputs.npz');actual=np.load(out/'outputs.npz');results={}
        for name in target.files:
            a=actual[name].astype(np.float64);b=target[name].astype(np.float64);rmse=float(np.sqrt(np.mean((a-b)**2)))
            shared=old['results']['shared']['actual_errors'][name]['rmse']
            results[name]=dict(rmse=rmse,shared_rmse=shared,ratio_to_shared=rmse/shared,
                cosine=float(np.vdot(a,b)/(np.linalg.norm(a)*np.linalg.norm(b))),mean_bias_per_class=(a-b).mean((0,2,3)).tolist())
        result=dict(status='completed_actual_post_ptq_probe',copied_bias_uses=len(clones),model_sha256=sha(model_path),board_directory=board,results=results,
            source_ptq_sha256=sha(original_path),verification_sha256=sha(out/'verification.json'),source_sha256=sha(__file__),
            scope='Four actual same feature cases, zero plus3train. Post-PTQ bias-only duplication with no recalibration. Not full-detector COCO, final-test, four-view or vehicle acceptance.')
        (out/'comparison.json').write_text(json.dumps(result,indent=2));state['result']=result;save('complete');print(json.dumps(dict(status=result['status'],copied_bias_uses=len(clones),results=results)),flush=True)
    except Exception as error:state['error']=repr(error);save('failed');raise
    finally:(out/'source.py').write_bytes(Path(__file__).read_bytes())


if __name__=='__main__':main()
