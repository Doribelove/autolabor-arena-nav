#!/usr/bin/env python3
"""Append only new matched training crops to a verified paired feature cache."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys
import time

import cv2
import numpy as np
import torch

from fit_output_bias import nv12_from_tensor
from load_six_residual import load_folded_refiner
from native_refiner import crop_tensor
from train_native import ROOT, overlap

WORK=ROOT/'runtime/fcos_goal_20261108'


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False);started=time.monotonic();state=dict(status='checking_actual_matched_train_data')
    def save(stage):state.update(status=stage,elapsed_s=time.monotonic()-started);(out/'controller.json').write_text(json.dumps(state,indent=2))
    try:
        base=WORK/'six_quant_feature_cache';mine=WORK/'matched_center_crops';data=WORK/'data_v19_eyad_extra'
        old=json.loads((base/'manifest.json').read_bytes());old_proof=json.loads((base/'float_preparation.json').read_bytes());mining=json.loads((mine/'manifest.json').read_bytes())
        if old['status']!='complete'or not old['all11111_original_bpu_logits_exact']or mining['status']!='complete':raise ValueError('Completed real base feature cache and matched train mining required')
        if sha(base/'features.npz')!=old['actual_features_sha256']or sha(mine/'rows.json')!=mining['rows_sha256']:
            raise ValueError('Actual input feature/mining artifacts changed')
        if sha(data/'manifest.json')!=old_proof['data_manifest_sha256']or sha(data/'manifest.json')!=mining['data_manifest_sha256']:
            raise ValueError('Matched training source version differs')
        for name,digest in old_proof['protected_split_sha256'].items():
            if sha(data/name)!=digest:raise ValueError('Protected split changed')
        doc=json.loads((data/'instances_train.json').read_bytes());images={r['id']:r for r in doc['images']};annotations={r['id']:r for r in doc['annotations']}
        rows=json.loads((mine/'rows.json').read_bytes())
        for row in rows:
            a=annotations[row['annotation_id']];im=images[a['image_id']];x,y,w,h=a['bbox'];gt=[x,y,x+w,y+h]
            if (row['split']!='train'or row['file_name']!=im['file_name']or row['target']!=a['category_id']-1
                    or row['target']not in im['supervised_classes']or row['gt_box']!=gt
                    or overlap(np.asarray(row['box']),np.asarray([gt]))[0]<.5):raise ValueError('Matched crop label/geometry differs from unchanged train GT')
        torch.set_num_threads(2);cv2.setNumThreads(1);torch.backends.cudnn.allow_tf32=False;torch.backends.cuda.matmul.allow_tf32=False
        network,_=load_folded_refiner(WORK/'ptq_six_residual/export/full_float_model.pt');network.cuda().eval()
        if sha(WORK/'ptq_six_residual/export/full_float_model.pt')!=old_proof['source_model_sha256']:raise ValueError('Frozen backbone source changed')
        features=[];batch=[];prepared=[];image=None;last=None
        def flush():
            if batch:
                with torch.no_grad():features.append(network.pool(network.backbone(torch.stack(batch).cuda())[-1]).flatten(1).cpu().numpy())
                batch.clear()
        save('actual_new_matched_float_crops')
        with(out/'new_inputs.nv12').open('wb')as stream:
            for i,row in enumerate(rows):
                if row['file_name']!=last:
                    image=cv2.imread(str(data/row['file_name']));last=row['file_name']
                    if image is None or sha(data/row['file_name'])!=row['image_sha256']:raise ValueError('Matched training pixels changed')
                tensor=crop_tensor(image,row['box'],context=row['context']);payload=nv12_from_tensor(tensor.numpy()[None]);stream.write(payload)
                prepared.append(dict(row,nv12_sha256=hashlib.sha256(payload).hexdigest()));batch.append(tensor)
                if len(batch)==8:flush()
                if i%400==0:print(json.dumps(dict(stage='new_matched_float',row=i,total=len(rows))),flush=True)
        flush();extra_float=np.concatenate(features);del network;torch.cuda.empty_cache()
        old_job=json.loads((base/'job.json').read_bytes());d=old_job['deployment'];runtime=json.loads((WORK/'binding_optimized2/manifest.json').read_bytes())
        if sha(base/'job.json')!=old['job_sha256']or d['model_sha256']!=old['feature_tap_model_sha256']:raise ValueError('Original actual feature model/job changed')
        worker_job=dict(deployment=d,rows=[dict(split='train',nv12_sha256=r['nv12_sha256'])for r in prepared])
        (out/'new_job.json').write_text(json.dumps(worker_job,indent=2));ssh=['ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=5','root@192.168.10.100']
        with(WORK/'offline_board_validation.lock').open('a')as lock:
            save('waiting_other_actual_board_task');fcntl.flock(lock,fcntl.LOCK_EX)
            actual=subprocess.check_output(ssh+['sha256sum '+shlex.quote(d['library'])],text=True).split()[0]
            if actual!=runtime['files'][d['library']]:raise ValueError('Pinned tensor executor changed')
            board=subprocess.check_output(ssh+['mktemp -d /map/conbine_navigation/fcos-matched-cache-XXXXXXXX'],text=True).strip()
            if not board.startswith('/map/conbine_navigation/fcos-matched-cache-'):raise ValueError('Unexpected private directory')
            state['board_directory']=board
            for p,name in[(out/'new_job.json','job.json'),(ROOT/'tools/fcos_selftest/six_feature_cache_worker.py','worker.py'),
                (ROOT/'distribution/j6m_bpu_navigation/tools/native_tensor.py','native_tensor.py')]:
                subprocess.run(['scp','-q',str(p),'root@192.168.10.100:'+board+'/'+name],check=True,timeout=120)
            command=['env','LD_LIBRARY_PATH='+runtime['board']+'/lib:/usr/hobot/lib',
                'PYTHONPATH='+board+':/map/robot_j6m_navigation_20260907/bpu_lab_20260905/vendor/python311',
                'OPENBLAS_NUM_THREADS=1','OMP_NUM_THREADS=1','python3',board+'/worker.py','--root',board]
            with(out/'new_inputs.nv12').open('rb')as stream,(out/'worker.log').open('wb')as log:
                process=subprocess.Popen(ssh+[shlex.join(command)],stdin=stream,stdout=log,stderr=subprocess.STDOUT)
                state['active_child']=dict(pid=process.pid,command=command);save('actual_new_matched_bpu_features');code=process.wait();state.pop('active_child',None)
                if code:raise RuntimeError('Actual new-crop feature worker returned '+str(code))
            for name in['result.json','features.npz']:
                subprocess.run(['scp','-q','root@192.168.10.100:'+board+'/'+name,str(out/('new_'+name))],check=True,timeout=120)
        measured=json.loads((out/'new_result.json').read_bytes());extra=np.load(out/'new_features.npz');old_actual=np.load(base/'features.npz')
        if sha(out/'new_features.npz')!=measured['features_sha256']or measured['rows']!=len(prepared):raise ValueError('Actual extra feature output identity differs')
        count=old['train_rows'];merged={name:np.concatenate([old_actual[name][:count],extra[name],old_actual[name][count:]])for name in ['features','logits','vendor_infer_ms']}
        np.savez_compressed(out/'features.npz',**merged)
        previous_float=np.load(base/'float_train.npz');targets=np.concatenate([previous_float['targets'],np.asarray([r['target']for r in prepared],np.int64)])
        np.savez_compressed(out/'float_train.npz',features=np.concatenate([previous_float['features'],extra_float]),targets=targets)
        os.link(base/'float_validation.npz',out/'float_validation.npz')
        if sha(base/'train_rows.json')!=old_proof['train_rows_sha256']:raise ValueError('Original train target table changed')
        training=json.loads((base/'train_rows.json').read_bytes())+prepared;(out/'train_rows.json').write_text(json.dumps(training,indent=2))
        job=dict(deployment=d,rows=old_job['rows'][:count]+worker_job['rows']+old_job['rows'][count:],
            source_segments=dict(base_cache_manifest_sha256=sha(base/'manifest.json'),new_job_sha256=sha(out/'new_job.json')))
        (out/'job.json').write_text(json.dumps(job,indent=2));proof=dict(old_proof)
        proof.pop('train_input_sha256',None)
        proof.update(train_rows=len(training),positive_crops=int((targets>=0).sum()),outside_crops=int((targets<0).sum()),
            float_train_sha256=sha(out/'float_train.npz'),float_validation_sha256=sha(out/'float_validation.npz'),train_rows_sha256=sha(out/'train_rows.json'),
            training_input_segments=[dict(path=str(base/'train_inputs.nv12'),sha256=old_proof['train_input_sha256'],rows=count),
                dict(path=str(out/'new_inputs.nv12'),sha256=sha(out/'new_inputs.nv12'),rows=len(prepared))])
        (out/'float_preparation.json').write_text(json.dumps(proof,indent=2))
        np.testing.assert_array_equal(merged['logits'][len(training):],old_actual['logits'][count:])
        result=dict(status='complete',train_rows=len(training),positive_crops=proof['positive_crops'],outside_crops=proof['outside_crops'],validation_rows=old['validation_rows'],
            all11111_original_bpu_logits_exact=True,validation_evidence_reused_by_sha=True,source_base_cache_manifest_sha256=sha(base/'manifest.json'),
            source_mining_manifest_sha256=sha(mine/'manifest.json'),additional_matched_training_crops=len(prepared),
            feature_tap_model_sha256=d['model_sha256'],actual_features_sha256=sha(out/'features.npz'),float_preparation_sha256=sha(out/'float_preparation.json'),
            job_sha256=sha(out/'job.json'),source_sha256=sha(__file__),scope='Only new matched train crops recomputed/inferred. Original7854train and11111val features reused by exact SHA and positions. Classification target from unchanged train GT, no val/test optimizer access.')
        (out/'manifest.json').write_text(json.dumps(result,indent=2));state['result']=result;save('completed_matched_training_extension')
        code='import pathlib,hashlib; p=pathlib.Path('+repr(board+'/features.npz')+'); assert hashlib.sha256(p.read_bytes()).hexdigest()=='+repr(measured['features_sha256'])+'; p.unlink()'
        subprocess.run(ssh+['python3 -c '+shlex.quote(code)],check=True,timeout=60)
        (out/'temporary_board_feature_copy_removed.json').write_text(json.dumps(dict(path=board+'/features.npz',host_sha256=measured['features_sha256'],host_complete_copy_preserved=True)))
        print(json.dumps(result),flush=True)
    except Exception as error:state['error']=repr(error);save('failed');raise
    finally:(out/'source.py').write_bytes(Path(__file__).read_bytes())


if __name__=='__main__':main()
