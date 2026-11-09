#!/usr/bin/env python3
"""Finish a specific target-object training run, then privately validate its HBM."""
import argparse
import datetime
import fcntl
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
WORK = ROOT/'runtime/fcos_goal_20261108'


def read(path):return json.loads(Path(path).read_bytes())
def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def write(path,value):Path(path).write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n')


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--unit',required=True)
    parser.add_argument('--trainer-pid',type=int,required=True)
    parser.add_argument('--data',type=Path,required=True)
    parser.add_argument('--policy',type=Path,required=True)
    parser.add_argument('--selection',choices=['target','balanced'],default='balanced')
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    state=dict(status='waiting_for_specific_target_training',steps=[],trainer_pid=args.trainer_pid,
        scope='Only actual completed target training followed by private nash-m HBM generation and two saved-validation checks. No production profile, ROS, camera, navigation, motion or final-test changes.')
    (out/'source.py').write_bytes(Path(__file__).read_bytes())
    def save(status):
        state.update(status=status,updated=datetime.datetime.now().astimezone().isoformat());write(out/'controller.json',state)
    def run(name,command):
        save(name);started=time.monotonic()
        with (out/(name+'.log')).open('wb')as log:
            process=subprocess.Popen(list(map(str,command)),cwd=ROOT,stdout=log,stderr=subprocess.STDOUT)
            state['active_child']=dict(pid=process.pid,command=list(map(str,command)));save(name)
            code=process.wait()
        state.pop('active_child',None);state['steps'].append(dict(name=name,returncode=code,seconds=time.monotonic()-started))
        if code:raise RuntimeError(name+' returned '+str(code))
    def python(name,*values):return [sys.executable,ROOT/'tools/fcos_selftest'/name,*values]
    try:
        while True:
            text=subprocess.check_output(['systemctl','--user','show',args.unit,'-p','ActiveState','-p','MainPID','-p','ExecMainStatus'],text=True)
            value=dict(line.split('=',1)for line in text.splitlines());state['observed_training_unit']=value;save(state['status'])
            if value['ActiveState']not in ['active','activating','deactivating']:
                if value['ExecMainStatus']!='0':raise RuntimeError('Specific training ended with an error')
                break
            if int(value['MainPID'])!=args.trainer_pid or not(Path('/proc')/str(args.trainer_pid)).exists():
                raise RuntimeError('Specific training process changed or disappeared')
            time.sleep(15)
        actual=read(args.run/'run.json')
        if actual['status']!='float_training_complete' or actual['completed_epochs']!=actual['args']['epochs']:
            raise RuntimeError('Training stopped before normal completion; no automatic deployment work will run')
        run('select_completed_checkpoint',python('select_vehicle_checkpoint.py','--run',args.run,'--policy',args.policy,'--output',out/'selection.json'))
        selection=read(out/'selection.json');chosen=selection['selected'].get(args.selection)
        state['selection_kind']=args.selection
        initial=next(row for row in selection['candidates']if row['epoch']==0)
        if not chosen or chosen['epoch']==0 or chosen['vehicle_five_class_mean_ap50']<=initial['vehicle_five_class_mean_ap50']+.005:
            save('completed_without_improved_selected_candidate');return
        checkpoint=Path(chosen['checkpoint'])
        if sha(checkpoint)!=chosen['checkpoint_sha256']:raise ValueError('Selected immutable checkpoint bytes changed')
        state['selected']=chosen;save('selected_actual_completed_checkpoint')
        reference=out/'float_reference';parent=out/'ptq_source';job=out/'ptq_unshared'
        run('check_float_resolution',python('evaluate_resolution.py','--checkpoint',checkpoint,'--data',args.data,'--sizes','1280','--output',reference))
        run('export_train_calibration',python('prepare_resolution_ptq.py','--checkpoint',checkpoint,'--data',args.data,'--size','1280',
            '--float-reference',reference/'size_1280','--target-calibration-per-class','4','--output',parent))
        run('separate_parameter_storage',python('prepare_unshared_fcos_ptq.py','--source-job',parent,'--output',job))
        config=read(job/'compile.yaml');config['compiler_parameters']['optimize_level']='O0'
        config['calibration_parameters']['calibration_type']='default';write(job/'compile.yaml',config)
        run('actual_nash_m_compile',python('oe391_run.py','--engine','box64','--preload-mode','full','--timeout','28800',
            '--cwd',job,'--report',job/'process.json','--',ROOT/'tools/fcos_selftest/compile_optimized.py',
            '--config',job/'compile.yaml','--verification',job/'export/verification.json'))
        if read(job/'process.json')['returncode']!=0:raise RuntimeError('Actual inner compiler did not succeed')
        run('actual_public_board_validation',python('validate_compiled_candidate.py','--compile-job',job,'--compiler-pid','0',
            '--export',parent/'export','--transform-report',job/'export/verification.json','--data',args.data,
            '--board-root','/tmp','--candidate',out/'candidate','--validation',out/'public_board_validation','--output',out/'public_postcompile'))
        # A clearly named evaluation view permits reuse of the existing saved
        # validator. Original instances_val.json in the real dataset is kept.
        view=out/'vehicle_validation_view';view.mkdir();(view/'images').symlink_to(args.data.resolve()/'images')
        (view/'instances_val.json').write_bytes((args.data/'instances_vehicle_val.json').read_bytes())
        write(view/'manifest.json',dict(training_eligible=False,evaluation_only=True,source_data=str(args.data.resolve()),
             source_manifest_sha256=sha(args.data/'manifest.json'),source_annotation_sha256=sha(view/'instances_val.json')))
        with (WORK/'offline_board_validation.lock').open('a')as lock:
            save('waiting_for_private_vehicle_validation');fcntl.flock(lock,fcntl.LOCK_EX)
            run('actual_vehicle_board_validation',python('evaluate_bpu_saved.py','--profile',out/'candidate/candidate_profile.json',
                '--data',view,'--split','val','--float-onnx',parent/'export/fcos_selftest6.onnx',
                '--board-root','/tmp','--output',out/'vehicle_board_validation'))
        reports={}
        for domain in ['public','vehicle']:
            directory=out/(domain+'_board_validation');comparison=read(directory/'comparison.json')
            for mode in ['float','bpu']:
                source=directory/('float_predictions.json'if mode=='float'else'bpu_results.json')
                run('coco_'+domain+'_'+mode,python('audit_operating_points.py','--annotations',
                    args.data/'instances_val.json'if domain=='public'else view/'instances_val.json',
                    '--predictions',source,'--output',directory/(mode+'_coco.json')))
            drops=[v for v in comparison['ap50_drop'].values()if v is not None]
            reports[domain]=dict(comparison_sha256=sha(directory/'comparison.json'),ap50_drop=comparison['ap50_drop'],
                bpu_ap50={k:v['ap50']for k,v in comparison['bpu']['per_class'].items()},
                quantization_within_02=all(v<=.02 for v in drops),bpu_task_p95_ms=comparison['bpu_timing_ms']['vendor_infer_ms']['p95'])
        write(out/'decision.json',dict(selected=chosen,reports=reports,production_activated=False,
            note='Actual O0 precision/latency evidence only. Full live four-view/map/metric-XY acceptance and possible O1 optimization remain separate.'))
        state['result']=reports;save('completed_target_hbm_validation')
    except Exception as error:
        state['error']=repr(error);save('failed');raise


if __name__=='__main__':main()
