#!/usr/bin/env python3
"""Optimize a completed target HBM only after measured O0 accuracy and timing."""
import argparse
import datetime
import fcntl
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[2]
WORK=ROOT/'runtime/fcos_goal_20261108'


def read(path):return json.loads(Path(path).read_bytes())
def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def write(path,value):Path(path).write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n')


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--source',type=Path,required=True)
    parser.add_argument('--wait-unit',required=True)
    parser.add_argument('--wait-pid',type=int,required=True)
    parser.add_argument('--data',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();source=args.source.resolve();out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    (out/'source.py').write_bytes(Path(__file__).read_bytes())
    state=dict(status='waiting_for_actual_o0_validation',steps=[],prerequisite_pid=args.wait_pid,
        scope='Private candidate inference on saved inputs. Conditional O1 recompile of the identical saved PTQ, never recalibrate or retrain. No final tests, cameras, ROS, map, navigation or production activation.')
    def save(status):
        state.update(status=status,updated=datetime.datetime.now().astimezone().isoformat());write(out/'controller.json',state)
    def run(name,command):
        save(name);started=time.monotonic()
        with(out/(name+'.log')).open('wb')as log:
            process=subprocess.Popen(list(map(str,command)),cwd=ROOT,stdout=log,stderr=subprocess.STDOUT)
            state['active_child']=dict(pid=process.pid,command=list(map(str,command)));save(name);code=process.wait()
        state.pop('active_child',None);state['steps'].append(dict(name=name,returncode=code,seconds=time.monotonic()-started))
        if code:raise RuntimeError(name+' returned '+str(code))
    def python(name,*values):return [sys.executable,ROOT/'tools/fcos_selftest'/name,*values]
    def canonical_accuracy(directory):
        reports={}
        for domain in ['public','vehicle']:
            folder=directory/(domain+'_board_validation')
            fp,bpu=read(folder/'float_coco.json'),read(folder/'bpu_coco.json')
            drops={c:v['coco_ap50']-bpu['per_class'][c]['coco_ap50'] for c,v in fp['per_class'].items()if v['coco_ap50']is not None}
            reports[domain]=dict(ap50_drop=drops,all_measured_classes_within_02=all(v<=.02 for v in drops.values()),
                float_coco_sha256=sha(folder/'float_coco.json'),bpu_coco_sha256=sha(folder/'bpu_coco.json'))
        return reports
    try:
        while True:
            text=subprocess.check_output(['systemctl','--user','show',args.wait_unit,'-p','ActiveState','-p','MainPID','-p','ExecMainStatus'],text=True)
            observed=dict(line.split('=',1)for line in text.splitlines());state['observed_unit']=observed;save(state['status'])
            if observed['ActiveState']not in ['active','activating','deactivating']:
                if observed['ExecMainStatus']!='0':raise RuntimeError('Actual O0 prerequisite failed')
                break
            if int(observed['MainPID'])!=args.wait_pid or not(Path('/proc')/str(args.wait_pid)).exists():
                raise RuntimeError('Expected the same actual O0 validation process')
            time.sleep(15)
        if read(source/'controller.json')['status']!='completed_target_hbm_validation':
            raise RuntimeError('O0 did not complete its two actual board validations')
        accuracy=canonical_accuracy(source);state['o0_canonical_accuracy']=accuracy
        if not all(v['all_measured_classes_within_02']for v in accuracy.values()):
            save('o0_precision_requires_followup');return
        timing=read(source/'vehicle_board_validation/comparison.json')['bpu_timing_ms']['vendor_infer_ms']['p95']
        state['o0_task_p95_ms']=timing
        job=out/'compile_o1';candidate=source/'candidate/candidate_profile.json'
        if timing>15:
            run('prepare_same_ptq_o1',python('prepare_unshared_o1.py','--source-job',source/'ptq_unshared',
                '--board-report',source/'public_board_validation/comparison.json','--output',job))
            run('actual_o1_compile',python('oe391_run.py','--engine','box64','--preload-mode','full','--timeout','28800',
                '--cwd',job,'--report',job/'process.json','--',ROOT/'tools/fcos_selftest/compile_saved_ptq.py',
                '--config',job/'compile.yaml','--ptq',job/'fcos_selftest6_ptq.onnx','--verification',job/'verification.json'))
            if read(job/'process.json')['returncode']!=0:raise RuntimeError('Actual inner O1 compiler failed')
            run('actual_public_o1_validation',python('validate_compiled_candidate.py','--compile-job',job,'--compiler-pid','0',
                '--export',source/'ptq_source/export','--transform-report',source/'ptq_unshared/export/verification.json',
                '--reference',source/'public_board_validation','--data',args.data,'--board-root','/tmp',
                '--candidate',out/'candidate','--validation',out/'public_board_validation','--output',out/'public_postcompile'))
            candidate=out/'candidate/candidate_profile.json'
            with(WORK/'offline_board_validation.lock').open('a')as lock:
                save('waiting_for_o1_vehicle_validation');fcntl.flock(lock,fcntl.LOCK_EX)
                run('actual_vehicle_o1_validation',python('evaluate_bpu_saved.py','--profile',candidate,
                    '--data',source/'vehicle_validation_view','--split','val','--float-onnx',source/'ptq_source/export/fcos_selftest6.onnx',
                    '--reuse-reference',source/'vehicle_board_validation','--board-root','/tmp','--output',out/'vehicle_board_validation'))
            for domain in ['public','vehicle']:
                folder=out/(domain+'_board_validation')
                annotation=args.data/'instances_val.json'if domain=='public'else source/'vehicle_validation_view/instances_val.json'
                for mode in ['float','bpu']:
                    predictions=folder/('float_predictions.json'if mode=='float'else'bpu_results.json')
                    run('coco_'+domain+'_'+mode,python('audit_operating_points.py','--annotations',annotation,
                        '--predictions',predictions,'--output',folder/(mode+'_coco.json')))
            state['o1_canonical_accuracy']=canonical_accuracy(out)
        with(WORK/'offline_board_validation.lock').open('a')as lock:
            save('waiting_for_saved_four_view_benchmark');fcntl.flock(lock,fcntl.LOCK_EX)
            run('actual_saved_four_view_protocol',python('benchmark_fcos_saved.py','--profile',candidate,
                '--output',out/'four_view_benchmark'))
        benchmark=read(out/'four_view_benchmark/benchmark.json')
        final_accuracy=state.get('o1_canonical_accuracy',accuracy)
        write(out/'decision.json',dict(profile=str(candidate),profile_sha256=sha(candidate),canonical_accuracy=final_accuracy,
            bpu_task_p95_ms=benchmark['vendor_infer_ms']['p95'],saved_four_view_groups_per_s=benchmark['four_view_groups_per_s'],
            saved_four_view_host_call_p95_ms=benchmark['host_call_ms']['p95'],production_activated=False,
            note='Actual saved-image protocol benchmark; live capture-to-map and independent metricXY are not measured. Original and supplied final-test images remain sealed.'))
        state['result']=dict(profile=str(candidate),bpu_task_p95_ms=benchmark['vendor_infer_ms']['p95'],
            saved_four_view_groups_per_s=benchmark['four_view_groups_per_s']);save('completed_saved_pipeline_measurement')
    except Exception as error:
        state['error']=repr(error);save('failed');raise


if __name__=='__main__':main()
