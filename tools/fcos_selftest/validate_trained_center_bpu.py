#!/usr/bin/env python3
"""Wait for the real18-output compiler, then validate saved NV12 on J6M."""
import argparse
import datetime
import fcntl
import hashlib
import json
from pathlib import Path
import shlex
import subprocess
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
WORK = ROOT / 'runtime/fcos_goal_20261108'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def worker(root):
    from fcos_center_tensor import ResidentFcosCenterTensor, decode_center, merge_center_predictions
    from fcos_decode import decode
    job = json.loads((root/'job.json').read_bytes()); deployment = job['deployment']
    size = deployment['input_size']; predictions, timings = [], []
    with ResidentFcosCenterTensor(deployment['library'], root/'model.hbm', deployment['model_name'], deployment['model_sha256']) as engine:
        if engine.binding.input_size != size or list(engine.binding.strides) != deployment['strides']:
            raise ValueError('Actual compiled geometry differs from verified float export')
        for index, row in enumerate(job['images']):
            payload = sys.stdin.buffer.read(size*size*3//2)
            if hashlib.sha256(payload).hexdigest() != row['nv12_sha256']:
                raise ValueError('Actual saved NV12 input identity differs')
            if index == 0:
                for _ in range(5):
                    engine.infer(payload)
            started = time.monotonic()
            main, auxiliary, timing = engine.infer(payload)
            before_decode = time.monotonic()
            geometry = row['geometry']; sx,sy = geometry['scale_x'],geometry['scale_y']
            width,height = geometry['width'],geometry['height']
            original = []
            for value in decode(main, min_confidence=.05, strides=engine.binding.strides, input_size=size):
                x,y,right,bottom = value['bbox_model_px']
                box = [min(width,max(0,x/sx)),min(height,max(0,y/sy)),min(width,max(0,right/sx)),min(height,max(0,bottom/sy))]
                if box[2]>box[0] and box[3]>box[1]:
                    original.append(dict(class_id=value['class_id'],confidence=value['confidence'],bbox_original=box))
            additions = decode_center(auxiliary, [sx,sy], row['valid_size'], [width,height])
            predictions.append(merge_center_predictions(original, additions, [sx,sy]))
            returned = time.monotonic()
            timing.update(decode_ms=(returned-before_decode)*1000, saved_input_infer_decode_ms=(returned-started)*1000)
            timings.append(timing)
            if index in [0,120]:
                np.savez_compressed(root/('raw_%04d.npz'%index), **{'fcos_%02d'%i:value for i,value in enumerate(main)},
                    **{'aux_%02d'%i:value for i,value in enumerate(auxiliary)})
        metadata = engine.metadata
        if sys.stdin.buffer.read(1):
            raise ValueError('Trailing saved NV12 data')
    (root/'results.json').write_text(json.dumps(dict(metadata=metadata, model_sha256=deployment['model_sha256'],
        predictions=predictions, timings=timings, input_transport='stdin_stream'),indent=2))


def observed_unit(unit):
    raw = subprocess.check_output(['systemctl','--user','show',unit,'-p','MainPID','-p','ActiveState','-p','ExecMainStatus'],text=True)
    return dict(line.split('=',1) for line in raw.splitlines())


def distribution(values):
    return dict(median=float(np.median(values)),p95=float(np.percentile(values,95)),maximum=float(max(values)))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--worker',type=Path)
    parser.add_argument('--output',type=Path)
    parser.add_argument('--compile-unit',default='autolabor-fcos-trained-center-compile.service')
    parser.add_argument('--compile-job',type=Path,default=WORK/'compile_trained_center1280_pruned')
    parser.add_argument('--source-job',type=Path,default=WORK/'ptq_trained_center1280')
    parser.add_argument('--decoder-proof',type=Path,default=WORK/'center_board_decoder_probe')
    args = parser.parse_args()
    if args.worker:
        return worker(args.worker)
    out = args.output.resolve(); out.mkdir(parents=True,exist_ok=False)
    state = dict(status='checking_float_decoder_proof',steps=[],scope='Actual18-output HBM inspection and fixed166 saved-NV12 validation. Main detector and selected trained center layers on BPU if actual placement confirms it. No ROI-refiner, final-test, four-view, capture/map or vehicle acceptance claim.')
    started = time.monotonic()
    def save(stage):
        state.update(status=stage,updated=datetime.datetime.now().astimezone().isoformat(),elapsed_s=time.monotonic()-started)
        temporary=out/'controller.tmp';temporary.write_text(json.dumps(state,indent=2));temporary.replace(out/'controller.json')
    def run(stage,command,**kwargs):
        save(stage)
        with (out/(stage+'.log')).open('wb') as log:
            process=subprocess.Popen(list(map(str,command)),cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,**kwargs)
            state['active_child']=dict(pid=process.pid,command=list(map(str,command)));save(stage)
            code=process.wait()
        state['steps'].append(dict(stage=stage,pid=process.pid,returncode=code));state.pop('active_child',None)
        if code:raise RuntimeError(stage+' returned '+str(code))
    try:
        proof=json.loads((args.decoder_proof/'run.json').read_bytes())
        source=json.loads((args.source_job/'job.json').read_bytes())
        if (proof['status']!='numeric_decoder_and_binding_controls_passed' or not proof['full166_metrics_exact']
                or proof['export_job_sha256']!=sha(args.source_job/'job.json')):
            raise ValueError('Actual selected-center floating decoder proof required')
        for path,digest in proof['source_sha256'].items():
            if sha(path)!=digest:raise ValueError('Proven center decoder source changed')
        state['decoder_proof_sha256']=sha(args.decoder_proof/'run.json')
        state['source_job_sha256']=sha(args.source_job/'job.json')
        while True:
            current=observed_unit(args.compile_unit);state['observed_compile_unit']=current;save('waiting_actual18_output_compiler')
            if current['ActiveState'] not in ['active','activating','deactivating']:
                break
            if current['MainPID']=='0' or not (Path('/proc')/current['MainPID']).exists():
                raise RuntimeError('Compiler unit lacks its actual live parent')
            time.sleep(10)
        if current['ActiveState']=='failed' or current['ExecMainStatus']!='0':
            raise RuntimeError('Existing18-output compiler ended unsuccessfully')
        completion=json.loads((args.compile_job/'process.json').read_bytes())
        config=json.loads((args.compile_job/'compile.yaml').read_bytes())
        model=Path(config['model_parameters']['working_dir'])/(config['model_parameters']['output_model_file_prefix']+'.hbm')
        if completion['returncode']!=0 or not model.is_file() or not model.stat().st_size:
            raise RuntimeError('No actual completed18-output HBM artifact')
        state['hbm_sha256']=sha(model);state['compile_report_sha256']=sha(args.compile_job/'process.json')
        info_path=args.compile_job/'model_info.json'
        run('inspect_actual_hbm',[sys.executable,ROOT/'tools/fcos_selftest/oe391_run.py','--engine','box64','--preload-mode','minimal',
            '--timeout','180','--cwd',args.compile_job,'--report',args.compile_job/'inspect_process.json','--',
            ROOT/'tools/fcos_selftest/inspect_hbm.py','--model',model,'--output',info_path])
        info=json.loads(info_path.read_bytes())
        if info['sha256']!=sha(model) or len(info['graphs'])!=1 or info['march']!='nash-m':
            raise ValueError('Unexpected actual HBM identity/march/graph count')
        graph=info['graphs'][0]
        if len(graph['inputs'])!=2 or len(graph['outputs'])!=18:
            raise ValueError('Actual compiled full18 input/output count differs')
        state['actual_device_counts']=graph['device_counts']
        data=Path(source['data']);reference=WORK/'six_v4_1280_pruned_validation'
        previous=json.loads((reference/'comparison.json').read_bytes())
        input_job=json.loads((reference/'job.json').read_bytes())
        if (previous['checkpoint_sha256']!=source['proof']['base_checkpoint_sha256']
                or sha(reference/'job.json')!=previous['job_sha256'] or sha(data/'instances_val.json')!=previous['annotations_sha256']):
            raise ValueError('Saved NV12/main-weight/fixedval reference lineage differs')
        cache=WORK/'center_aux_feature_cache'
        rows=[json.loads(line)for line in (cache/'index.jsonl').read_text().splitlines()]
        rows=[row for row in rows if row['split']=='val']
        if len(rows)!=166 or len(input_job['images'])!=166:
            raise ValueError('Expected all166 fixed validation inputs')
        images=[]
        with (reference/'inputs.nv12').open('rb') as stream:
            for row,item in zip(rows,input_job['images']):
                if row['file_name']!=item['file_name'] or sha(data/row['file_name'])!=item['image_sha256']:
                    raise ValueError('Original source image identity changed')
                payload=stream.read(1280*1280*3//2)
                if hashlib.sha256(payload).hexdigest()!=item['nv12_sha256']:
                    raise ValueError('Original saved NV12 changed')
                plane=np.frombuffer(payload,np.uint8);n=1280*1280
                values=np.stack([plane[:n].reshape(1280,1280),plane[n::2].reshape(640,640).repeat(2,0).repeat(2,1),
                    plane[n+1::2].reshape(640,640).repeat(2,0).repeat(2,1)])[None].astype(np.float32)
                values=(values-128.)*.0078125
                if hashlib.sha256(values.tobytes()).hexdigest()!=row['input_tensor_sha256']:
                    raise ValueError('Saved actual center input tensor differs from float cache')
                images.append(dict(item,valid_size=row['valid_size']))
            if stream.read(1):raise ValueError('Trailing reference NV12 bytes')
        manifest=json.loads((WORK/'binding_optimized2/manifest.json').read_bytes())
        deployment=dict(library=manifest['board']+'/tensor_executor.so',runtime_library_path=manifest['board']+'/lib',
            model_name=graph['name'],model_sha256=sha(model),input_size=1280,strides=[8,16,32,64,128])
        job=dict(deployment=deployment,images=images,source_job_sha256=state['source_job_sha256'])
        (out/'job.json').write_text(json.dumps(job,indent=2))
        ssh=['ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=5','root@192.168.10.100']
        with (WORK/'offline_board_validation.lock').open('a') as lock:
            save('waiting_other_private_board_measurement');fcntl.flock(lock,fcntl.LOCK_EX)
            remote_hash=subprocess.check_output(ssh+['sha256sum '+shlex.quote(deployment['library'])],text=True).split()[0]
            if remote_hash!=manifest['files'][deployment['library']]:raise ValueError('Pinned tensor executor changed')
            board=subprocess.check_output(ssh+['mktemp -d /map/conbine_navigation/fcos-center18-XXXXXXXX'],text=True).strip()
            if not board.startswith('/map/conbine_navigation/fcos-center18-'):raise ValueError('Unexpected private board directory')
            state['actual_board_directory']=board
            files=[(model,'model.hbm'),(out/'job.json','job.json'),(Path(__file__),'worker.py'),
                (Path(__file__).with_name('fcos_center_tensor.py'),'fcos_center_tensor.py'),
                (ROOT/'distribution/j6m_bpu_navigation/surround/fcos_tensor.py','fcos_tensor.py'),
                (ROOT/'distribution/j6m_bpu_navigation/surround/fcos_decode.py','fcos_decode.py'),
                (ROOT/'distribution/j6m_bpu_navigation/tools/native_tensor.py','native_tensor.py')]
            for path,name in files:
                subprocess.run(['scp','-q',str(path),'root@192.168.10.100:'+board+'/'+name],check=True,timeout=120)
            remote_hash=subprocess.check_output(ssh+['sha256sum '+shlex.quote(board+'/model.hbm')],text=True).split()[0]
            if remote_hash!=deployment['model_sha256']:raise ValueError('HBM transfer identity mismatch')
            command=['env','LD_LIBRARY_PATH='+deployment['runtime_library_path']+':/usr/hobot/lib',
                'PYTHONPATH='+board+':/map/robot_j6m_navigation_20260907/bpu_lab_20260905/vendor/python311',
                'OPENBLAS_NUM_THREADS=1','OMP_NUM_THREADS=1','PYTHONDONTWRITEBYTECODE=1','python3',board+'/worker.py','--worker',board]
            with (reference/'inputs.nv12').open('rb') as stream:
                run('actual18_output_bpu_validation',ssh+[shlex.join(command)],stdin=stream)
            for name in ['results.json','raw_0000.npz','raw_0120.npz']:
                subprocess.run(['scp','-q','root@192.168.10.100:'+board+'/'+name,str(out/name)],check=True,timeout=120)
        actual=json.loads((out/'results.json').read_bytes())
        if actual['model_sha256']!=deployment['model_sha256'] or len(actual['predictions'])!=166:
            raise ValueError('Actual model or complete validation results differ')
        (out/'predictions.json').write_text(json.dumps(actual['predictions']))
        for label,path in [('float',args.decoder_proof/'predictions.json'),('bpu',out/'predictions.json')]:
            run(label+'_standard_coco',[sys.executable,ROOT/'tools/fcos_selftest/audit_operating_points.py',
                '--annotations',data/'instances_val.json','--predictions',path,'--output',out/(label+'_coco.json')])
        first=json.loads((out/'float_coco.json').read_bytes())['per_class'];second=json.loads((out/'bpu_coco.json').read_bytes())['per_class']
        report=dict(images=166,hbm_sha256=deployment['model_sha256'],actual_device_counts=graph['device_counts'],
            float_ap50={k:v['coco_ap50']for k,v in first.items()},bpu_ap50={k:v['coco_ap50']for k,v in second.items()},
            ap50_drop={k:v['coco_ap50']-second[k]['coco_ap50']for k,v in first.items()},
            timings={key:distribution([r[key]for r in actual['timings']])for key in actual['timings'][0]},
            decoder_proof_sha256=sha(args.decoder_proof/'run.json'),actual_board_directory=board,
            source_sha256={str(p):sha(p)for p,_ in files if p.suffix=='.py'},scope=state['scope'])
        (out/'comparison.json').write_text(json.dumps(report,indent=2))
        within=all(v<=.02 for v in report['ap50_drop'].values())
        all_bpu=graph['device_counts'].get('Bpu',0)>0 and not any(n['device'] not in ['Bpu']for n in graph['nodes'])
        (out/'decision.json').write_text(json.dumps(dict(status='QUANTIZATION_ONLY_PASS'if within and all_bpu else'NOT_ACCEPTED',
            precision_loss_within_target=within,actual_all_bpu=all_bpu,production_changed=False,
            note='Quantization comparison alone cannot establish public final-test or vehicle acceptance.'),indent=2))
        state['result']=report;save('completed_actual18_output_validation')
    except Exception as error:
        state['error']=repr(error);save('failed');raise
    finally:
        (out/'source.py').write_bytes(Path(__file__).read_bytes())


if __name__=='__main__':
    main()
