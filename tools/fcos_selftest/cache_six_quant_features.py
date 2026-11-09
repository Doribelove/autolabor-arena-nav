#!/usr/bin/env python3
"""Cache paired float/actual-BPU features, retaining train/val roles explicitly."""
import argparse
import hashlib
import json
from pathlib import Path
import shlex
import subprocess
import sys
import time
import fcntl

import cv2
import numpy as np
import torch

from fit_six_class_refiner import SixObjects
from fit_output_bias import nv12_from_tensor
from load_six_residual import load_folded_refiner
from native_refiner import crop_tensor
from train_native import ROOT

WORK=ROOT/'runtime/fcos_goal_20261108'


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def prepare_train(data,out):
    manifest=json.loads((data/'manifest.json').read_bytes())
    if not manifest['training_eligible']or(data/'REVOCATION.json').exists():raise ValueError('Finalized clean training data required')
    for name,digest in manifest['preserved_split_sha256'].items():
        if sha(data/name)!=digest:raise ValueError('Protected split identity changed')
    doc=json.loads((data/'instances_train.json').read_bytes());image_lookup={r['id']:r for r in doc['images']}
    training_names={r['file_name']for r in doc['images']};known={}
    for annotation in doc['annotations']:
        x,y,w,h=annotation['bbox'];known.setdefault(image_lookup[annotation['image_id']]['file_name'],[]).append([x,y,x+w,y+h])
    positive=SixObjects(data).rows
    outside=json.loads((WORK/'six_objectness/comparison.json').read_bytes())['negative_records']
    rows=[]
    for row in positive:
        for context in SixObjects.contexts:rows.append(dict(row,context=context,role='train_positive'))
    for row in outside:
        if row['file_name']not in training_names or sha(data/row['file_name'])!=row['sha256']:
            raise ValueError('Known outside-task object is not an unchanged training source')
        if row['provenance']['kind']!='original_author_non_focus_object':raise ValueError('Explicit author outside-task object required')
        x,y,right,bottom=row['bbox_xyxy'];side=max(24,int(np.ceil(max(right-x,bottom-y)*1.8)))
        cx,cy=(x+right)/2,(y+bottom)/2;box=[cx-side/2,cy-side/2,cx+side/2,cy+side/2]
        if any(min(box[2],b[2])>max(box[0],b[0])and min(box[3],b[3])>max(box[1],b[1])for b in known.get(row['file_name'],[])):
            raise ValueError('Outside-task context overlaps a known target in latest training version')
        for context in SixObjects.contexts:rows.append(dict(file_name=row['file_name'],box=row['bbox_xyxy'],target=-1,
            context=context,role='train_known_outside',provenance=row['provenance']))
    if sum(r['target']<0 for r in rows)!=486:raise ValueError('Expected original486 known-outside crops')
    model,metadata=load_folded_refiner(WORK/'ptq_six_residual/export/full_float_model.pt');model.cuda().eval()
    source=WORK/'ptq_six_residual/export/full_float_model.pt'
    if sha(source)!=json.loads((WORK/'ptq_six_residual/job.json').read_bytes())['checkpoint_sha256']:
        raise ValueError('Frozen floating source model changed')
    features=[];batch=[];records=[];image=None;last_name=None;digests={};started=time.monotonic()
    def flush():
        if not batch:return
        with torch.no_grad():features.append(model.pool(model.backbone(torch.stack(batch).cuda())[-1]).flatten(1).cpu().numpy())
        batch.clear()
    with(out/'train_inputs.nv12').open('wb')as stream:
        for index,row in enumerate(rows):
            name=row['file_name']
            if name!=last_name:
                image=cv2.imread(str(data/name));last_name=name
                if image is None:raise ValueError('Cannot read actual training image')
                digests.setdefault(name,sha(data/name))
            if 'width'in row and image.shape[:2]!=(row['height'],row['width']):raise ValueError('Training source geometry changed')
            tensor=crop_tensor(image,row['box'],context=row['context']);payload=nv12_from_tensor(tensor.numpy()[None]);stream.write(payload)
            records.append(dict(row,split='train',image_sha256=digests[name],nv12_sha256=hashlib.sha256(payload).hexdigest()))
            batch.append(tensor)
            if len(batch)==8:flush()
            if index%600==0:print(json.dumps(dict(stage='actual_float_training_crops',row=index,total=len(rows),elapsed_s=time.monotonic()-started)),flush=True)
    flush();float_features=np.concatenate(features);targets=np.asarray([r['target']for r in records],np.int64)
    np.savez_compressed(out/'float_train.npz',features=float_features,targets=targets)
    (out/'train_rows.json').write_text(json.dumps(records,indent=2))
    prepared_dir=WORK/'six_residual_board_inputs';prepared=json.loads((prepared_dir/'evaluation.json').read_bytes())
    cache=WORK/'six_validation_cache'
    if sha(cache/'manifest.json')!=prepared['cache_manifest_sha256']:raise ValueError('Actual float validation feature cache differs')
    cache_meta=json.loads((cache/'manifest.json').read_bytes())
    if sha(cache/'index.jsonl')!=cache_meta['index_sha256']or sha(data/'instances_val.json')!=prepared['annotations_sha256']:
        raise ValueError('Fixed validation feature order/annotation identity changed')
    index=[json.loads(line)for line in(cache/'index.jsonl').read_text().splitlines()];lookup={}
    for image_index,row in enumerate(index):
        if sha(cache/row['features'])!=row['feature_sha256']:raise ValueError('Actual float val features changed')
        values=np.load(cache/row['features'])['features']
        for proposal,value in zip(row['valid_indices'],values):lookup[image_index,proposal]=value
    validation=np.stack([lookup[row['image_index'],row['proposal_index']]for row in prepared['rows']])
    expected=np.asarray([row['float_logits']for row in prepared['rows']]);outputs=[]
    with torch.no_grad():
        for start in range(0,len(validation),64):outputs.append(model.classifier(torch.from_numpy(validation[start:start+64]).cuda()[:,:,None,None]).flatten(1).cpu().numpy())
    observed=np.concatenate(outputs);np.testing.assert_allclose(observed,expected,rtol=2e-5,atol=2e-4)
    np.savez_compressed(out/'float_validation.npz',features=validation)
    del model;torch.cuda.empty_cache()
    proof=dict(status='actual_float_features_ready',train_rows=len(records),positive_crops=int((targets>=0).sum()),outside_crops=int((targets<0).sum()),
        validation_rows=len(validation),float_validation_original_head_max_abs=float(np.max(np.abs(observed-expected))),
        data_manifest_sha256=sha(data/'manifest.json'),protected_split_sha256=manifest['preserved_split_sha256'],
        float_train_sha256=sha(out/'float_train.npz'),float_validation_sha256=sha(out/'float_validation.npz'),train_rows_sha256=sha(out/'train_rows.json'),
        train_input_sha256=sha(out/'train_inputs.nv12'),source_model_sha256=sha(source),prepared_validation_sha256=sha(prepared_dir/'evaluation.json'))
    (out/'float_preparation.json').write_text(json.dumps(proof,indent=2))
    return records,prepared,proof


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--data',type=Path,required=True);parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False);started=time.monotonic();state=dict(status='waiting_actual_feature_tap_proof')
    def save(stage):state.update(status=stage,elapsed_s=time.monotonic()-started);(out/'controller.json').write_text(json.dumps(state,indent=2))
    try:
        while True:
            raw=subprocess.check_output(['systemctl','--user','show','autolabor-fcos-six-feature-tap-measure.service','-p','MainPID','-p','ActiveState'],text=True)
            current=dict(line.split('=',1)for line in raw.splitlines());state['observed_tap_unit']=current;save('waiting_actual_feature_tap_proof')
            if current['ActiveState']not in['active','activating','deactivating']:break
            if current['MainPID']=='0'or not(Path('/proc')/current['MainPID']).exists():raise ValueError('Tap proof unit lacks its live process')
            time.sleep(10)
        tap=WORK/'six_feature_tap_measure';check=json.loads((tap/'comparison.json').read_bytes())
        if check['status']!='actual_feature_tap_control_passed'or check['control']['maximum_abs_logit_difference']!=0:
            raise ValueError('Original actual64 BPU logits must remain exactly unchanged')
        torch.set_num_threads(2);cv2.setNumThreads(1);torch.backends.cudnn.allow_tf32=False;torch.backends.cuda.matmul.allow_tf32=False
        save('preparing_actual_train_float_features');records,prepared,proof=prepare_train(args.data,out)
        # Board job contains hashes/roles only. All targets remain in the host
        # training table; validation never becomes an optimizer source.
        rows=[dict(split='train',nv12_sha256=r['nv12_sha256'])for r in records]
        rows.extend(dict(split='val',nv12_sha256=r['nv12_sha256'])for r in prepared['rows'])
        d=json.loads((tap/'job.json').read_bytes())['deployment']
        tap_controller=json.loads((tap/'controller.json').read_bytes());d=dict(d,model=tap_controller['board_directory']+'/model.hbm')
        runtime=json.loads((WORK/'binding_optimized2/manifest.json').read_bytes())
        job=dict(deployment=d,rows=rows);(out/'job.json').write_text(json.dumps(job,indent=2))
        ssh=['ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=5','root@192.168.10.100']
        with(WORK/'offline_board_validation.lock').open('a')as lock:
            save('waiting_other_offline_board_task');fcntl.flock(lock,fcntl.LOCK_EX)
            remote_hash=subprocess.check_output(ssh+['sha256sum '+shlex.quote(d['library'])],text=True).split()[0]
            if remote_hash!=runtime['files'][d['library']]:raise ValueError('Pinned tensor executor changed')
            board=subprocess.check_output(ssh+['mktemp -d /map/conbine_navigation/fcos-six-cache-XXXXXXXX'],text=True).strip()
            if not board.startswith('/map/conbine_navigation/fcos-six-cache-'):raise ValueError('Unexpected private feature-cache path')
            state['board_directory']=board
            for path,name in[(out/'job.json','job.json'),(Path(__file__).with_name('six_feature_cache_worker.py'),'worker.py'),
                (ROOT/'distribution/j6m_bpu_navigation/tools/native_tensor.py','native_tensor.py')]:
                subprocess.run(['scp','-q',str(path),'root@192.168.10.100:'+board+'/'+name],check=True,timeout=120)
            command=['env','LD_LIBRARY_PATH='+runtime['board']+'/lib:/usr/hobot/lib',
                'PYTHONPATH='+board+':/map/robot_j6m_navigation_20260907/bpu_lab_20260905/vendor/python311',
                'OPENBLAS_NUM_THREADS=1','OMP_NUM_THREADS=1','python3',board+'/worker.py','--root',board]
            with(out/'worker.log').open('wb')as log:
                process=subprocess.Popen(ssh+[shlex.join(command)],stdin=subprocess.PIPE,stdout=log,stderr=subprocess.STDOUT)
                state['active_child']=dict(pid=process.pid,command=command);save('actual_train_and_val_bpu_features')
                try:
                    for path in[out/'train_inputs.nv12',WORK/'six_residual_board_inputs/inputs.nv12']:
                        with path.open('rb')as stream:
                            for chunk in iter(lambda:stream.read(2**20),b''):process.stdin.write(chunk)
                    process.stdin.close()
                except BrokenPipeError:
                    process.wait();raise RuntimeError('Actual BPU feature worker ended while streaming; inspect preserved log')
                code=process.wait()
                if code:raise RuntimeError('Actual BPU feature worker returned '+str(code))
                state.pop('active_child',None)
            for name in['result.json','features.npz']:
                subprocess.run(['scp','-q','root@192.168.10.100:'+board+'/'+name,str(out/name)],check=True,timeout=180)
        measured=json.loads((out/'result.json').read_bytes());values=np.load(out/'features.npz')
        if sha(out/'features.npz')!=measured['features_sha256']or measured['rows']!=len(rows):raise ValueError('Incomplete actual BPU features')
        count=len(records);old=json.loads((WORK/'six_residual_postcompile/bpu_results.json').read_bytes())
        expected=np.asarray([row['logits']for row in old['outputs']]);observed=values['logits'][count:]
        np.testing.assert_array_equal(observed,expected)
        result=dict(status='complete',train_rows=count,positive_crops=proof['positive_crops'],outside_crops=proof['outside_crops'],
            validation_rows=len(prepared['rows']),all11111_original_bpu_logits_exact=True,feature_tap_model_sha256=d['model_sha256'],
            actual_features_sha256=sha(out/'features.npz'),float_preparation_sha256=sha(out/'float_preparation.json'),job_sha256=sha(out/'job.json'),
            board_directory=board,source_sha256={str(p):sha(p)for p in[Path(__file__),Path(__file__).with_name('six_feature_cache_worker.py')]},
            scope='Paired actual float/quantized GAP features. Optimizer may read first train_rows with train-only targets; following fixed-val rows are evaluation only. Final tests not loaded, production unchanged.')
        (out/'manifest.json').write_text(json.dumps(result,indent=2));state['result']=result;save('completed_actual_paired_feature_cache')
        # Only this newly generated temporary output is removed after exact
        # host transfer verification; weights and source pixels remain intact.
        code='import pathlib,hashlib; p=pathlib.Path('+repr(board+'/features.npz')+'); assert hashlib.sha256(p.read_bytes()).hexdigest()=='+repr(measured['features_sha256'])+'; p.unlink()'
        subprocess.run(ssh+['python3 -c '+shlex.quote(code)],check=True,timeout=60)
        (out/'temporary_board_feature_copy_removed.json').write_text(json.dumps(dict(path=board+'/features.npz',host_sha256=measured['features_sha256'],host_complete_copy_preserved=True),indent=2))
        print(json.dumps(result),flush=True)
    except Exception as error:state['error']=repr(error);save('failed');raise
    finally:(out/'source.py').write_bytes(Path(__file__).read_bytes())


if __name__=='__main__':main()
