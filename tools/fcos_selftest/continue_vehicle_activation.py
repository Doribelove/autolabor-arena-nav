#!/usr/bin/env python3
"""Verify the deployed image protocol and install a measured vehicle candidate."""
import argparse
import copy
import datetime
import fcntl
import hashlib
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[2]
WORK=ROOT/'runtime/fcos_goal_20261108'
CLASSES=['cigarette','paper','leaf','stone','bottle','person']


def read(path):return json.loads(Path(path).read_bytes())
def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def write(path,value):Path(path).write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n')


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--source',type=Path,required=True)
    parser.add_argument('--wait-unit')
    parser.add_argument('--wait-pid',type=int)
    parser.add_argument('--accepted-profile',type=Path,help='Deploy the already measured version explicitly accepted by the user')
    parser.add_argument('--data',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--activate',action='store_true')
    args=parser.parse_args();out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    active=ROOT/'config/selftest_fcos.json';original_active=active.read_bytes()
    state=dict(status='waiting_for_measured_candidate',steps=[],wait_pid=args.wait_pid,
        initial_active_profile_sha256=hashlib.sha256(original_active).hexdigest(),activation_requested=args.activate,
        scope='Only a measured target-object model/profile update. No sensor, Qt, navigation, goal, velocity, cleaning, recording or final-test operation. Existing generic weights are retained.')
    if args.accepted_profile:
        state['user_acceptance']=dict(quote='效果足够了,足够好了',mode='Keep current measured version; do not continue numerical optimization',
            previous_numeric_targets_are_not_claimed_met=True)
    (out/'source.py').write_bytes(Path(__file__).read_bytes())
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
    ssh=['ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=5','root@192.168.10.100']
    def remote(values):return subprocess.check_output(ssh+[shlex.join(list(map(str,values)))],text=True,timeout=60)
    try:
        while not args.accepted_profile:
            if not args.wait_unit or args.wait_pid is None:raise ValueError('A normal follow-up requires the actual prerequisite unit and PID')
            text=subprocess.check_output(['systemctl','--user','show',args.wait_unit,'-p','ActiveState','-p','MainPID','-p','ExecMainStatus'],text=True)
            value=dict(line.split('=',1)for line in text.splitlines());state['observed_unit']=value;save(state['status'])
            if value['ActiveState']not in ['active','activating','deactivating']:
                if value['ExecMainStatus']!='0':raise RuntimeError('Actual speed/precision follow-up failed')
                break
            if int(value['MainPID'])!=args.wait_pid or not(Path('/proc')/str(args.wait_pid)).exists():
                raise RuntimeError('Specific speed/precision process changed')
            time.sleep(15)
        prerequisite=read(args.source/'controller.json')
        if args.accepted_profile:
            if prerequisite['status']!='completed_target_hbm_validation':raise ValueError('User accepted version needs actual completed HBM validation')
            original_profile=args.accepted_profile
            decision=read(args.source/'decision.json');state['accepted_measured_decision']=decision
        else:
            if prerequisite['status']!='completed_saved_pipeline_measurement':
                state['prerequisite_status']=prerequisite['status'];save('candidate_still_needs_precision_or_speed_work');return
            decision=read(args.source/'decision.json')
            if (not all(v['all_measured_classes_within_02']for v in decision['canonical_accuracy'].values())
                    or decision['bpu_task_p95_ms']>15 or decision['saved_four_view_groups_per_s']<5):
                state['measured_decision']=decision;save('candidate_still_needs_precision_or_speed_work');return
            original_profile=Path(decision['profile'])
        profile=read(original_profile)
        if args.accepted_profile:
            for domain in ['public','vehicle']:
                if read(args.source/(domain+'_board_validation/comparison.json'))['hbm_sha256']!=profile['deployment']['model_sha256']:
                    raise ValueError('User accepted model differs from actually measured model')
        if profile['active_model']!='trained_selftest6'or profile['required_classes']!=CLASSES:
            raise ValueError('Expected the actual learned six-class target model')
        if 'person'in profile['cleaning_classes']:raise ValueError('Person cannot be cleaning trash')
        staging=read(original_profile.parent/'staging.json');job=Path(staging['source_compile_job'])
        config=read(job/'compile.yaml');model=Path(config['model_parameters']['working_dir'])/(config['model_parameters']['output_model_file_prefix']+'.hbm')
        digest=profile['deployment']['model_sha256']
        if len(digest)!=64 or any(c not in '0123456789abcdef'for c in digest)or sha(model)!=digest:
            raise ValueError('Actual measured HBM identity differs')
        destination='/userdata/conbine_navigation/models/fcos_vehicle/'+digest+'/model.hbm'
        remote(['mkdir','-p',str(Path(destination).parent)])
        exists=remote(['python3','-c','from pathlib import Path;print(int(Path('+repr(destination)+').exists()))']).strip()=='1'
        if not exists:
            run('upload_persistent_hbm',['scp','-q',model,'root@192.168.10.100:'+destination+'.partial'])
            verify='import pathlib,hashlib,os; p=pathlib.Path('+repr(destination+'.partial')+'); assert hashlib.sha256(p.read_bytes()).hexdigest()=='+repr(digest)+'; os.replace(p,'+repr(destination)+')'
            remote(['python3','-c',verify])
        actual=remote(['sha256sum',destination]).split()[0]
        if actual!=digest:raise ValueError('Persistent board model hash differs')
        profile['deployment']['model']=destination;profile['deployment_stage']='vehicle_target_protocol_candidate'
        persistent=out/'persistent_candidate.json';write(persistent,profile)
        state['persistent_hbm']=dict(path=destination,sha256=digest);save('persistent_model_verified')
        with(WORK/'offline_board_validation.lock').open('a')as lock:
            save('waiting_for_exact_protocol_validation');fcntl.flock(lock,fcntl.LOCK_EX)
            for split in ['val','vehicle_val']:
                run('protocol_'+split,python('evaluate_detector_protocol.py','--profile',persistent,
                    '--data',args.data,'--split',split,'--output',out/('protocol_'+split)))
        vehicle=read(out/'protocol_vehicle_val/coco.json');public=read(out/'protocol_val/coco.json')
        if vehicle['thresholds_selected_on']!='validation'or public['thresholds_selected_on']!='validation':
            raise ValueError('Thresholds must come only from validation')
        points={}
        for category in CLASSES:
            report=public if category=='person'else vehicle
            operating=report['per_class'][category].get('operating')or{}
            point=operating.get('selected')
            if not operating.get('target_met')or not point or point['precision']<.85 or point['recall']<.75:
                if args.accepted_profile:
                    point=operating.get('best_f1')
                    if not point:raise ValueError('No measured operating point for '+category)
                else:
                    state['missing_operating_class']=category;save('runtime_protocol_operating_target_pending');return
            points[category]=point
        baseline=read(ROOT/'config/fcos_optimization_goal.json')['current_baseline']['validation_ap50']
        if not args.accepted_profile and any(public['per_class'][c]['coco_ap50']<baseline[c]-.03 for c in CLASSES[2:]):
            save('runtime_protocol_other_class_retention_pending');return
        profile['class_confidence_thresholds']={c:p['threshold']for c,p in points.items()}
        profile['deployment_stage']='vehicle_target_bpu_validated_on_saved_inputs'
        profile['threshold_selection']=dict(source='Actual JPEG94 BPU validation protocol; person uses original public validation',
            vehicle_report_sha256=sha(out/'protocol_vehicle_val/coco.json'),public_report_sha256=sha(out/'protocol_val/coco.json'),
            operating_points=points,final_test_used=False)
        if args.accepted_profile:
            profile['user_acceptance']=state['user_acceptance']
            profile['threshold_selection']['fallback_rule']='Validation bestF1 only if no P85/R75 operating point; actual point values retained'
        calibrated=out/'calibrated_profile.json';write(calibrated,profile)
        with(WORK/'offline_board_validation.lock').open('a')as lock:
            save('waiting_for_calibrated_protocol_benchmark');fcntl.flock(lock,fcntl.LOCK_EX)
            run('actual_calibrated_four_view_protocol',python('benchmark_fcos_saved.py','--profile',calibrated,
                '--output',out/'four_view_benchmark'))
        benchmark=read(out/'four_view_benchmark/benchmark.json')
        if not args.accepted_profile and (benchmark['vendor_infer_ms']['p95']>15 or benchmark['four_view_groups_per_s']<5):
            state['calibrated_benchmark']=dict(bpu_p95_ms=benchmark['vendor_infer_ms']['p95'],groups_per_s=benchmark['four_view_groups_per_s'])
            save('calibrated_runtime_speed_target_pending');return
        result=dict(profile=str(calibrated),profile_sha256=sha(calibrated),persistent_model=state['persistent_hbm'],
            vehicle_protocol_ap50={c:v['coco_ap50']for c,v in vehicle['per_class'].items()},
            public_protocol_ap50={c:v['coco_ap50']for c,v in public['per_class'].items()},operating_points=points,
            bpu_task_p95_ms=benchmark['vendor_infer_ms']['p95'],saved_four_view_groups_per_s=benchmark['four_view_groups_per_s'],
            saved_host_call_p95_ms=benchmark['host_call_ms']['p95'],production_activated=False,
            note='This specializes the current task to supplied physical objects. Old generic best retained. Final tests, live capture-to-map and independent metricXY remain unmeasured; original full optimization goal is not complete.')
        if args.accepted_profile:result['user_acceptance']=state['user_acceptance']
        if args.activate:
            if sha(active)!=state['initial_active_profile_sha256']:
                write(out/'decision.json',result);save('active_profile_changed_kept_reviewable_candidate');return
            (out/'selftest_fcos.before.json').write_bytes(original_active)
            temporary=active.with_name(active.name+'.vehicle_target.tmp');write(temporary,profile)
            os.chmod(temporary,active.stat().st_mode&0o777)
            with temporary.open('rb')as stream:os.fsync(stream.fileno())
            temporary.replace(active)
            result.update(production_activated=True,activation_effect='Profile file updated; no process/sensor/navigation restart or motion command')
        write(out/'decision.json',result);state['result']=result;save('completed_candidate_profile_update'if args.activate else'completed_reviewable_candidate')
    except Exception as error:
        state['error']=repr(error);save('failed');raise


if __name__=='__main__':main()
