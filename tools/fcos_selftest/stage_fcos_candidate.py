#!/usr/bin/env python3
"""Stage a compiled FCOS HBM/profile privately, without selecting it for ROS."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import shlex
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'distribution/j6m_bpu_navigation'))
from surround.fcos_tensor import FcosBinding

CLASSES=['cigarette','paper','leaf','stone','bottle','person']


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    p=argparse.ArgumentParser();p.add_argument('--model',type=Path,required=True);p.add_argument('--model-info',type=Path,required=True)
    p.add_argument('--export',type=Path,required=True);p.add_argument('--compile-job',type=Path,required=True)
    p.add_argument('--transform-report',type=Path);p.add_argument('--runtime-bundle',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--board-root',choices=['/map/conbine_navigation','/tmp'],default='/map/conbine_navigation')
    p.add_argument('--preprocess-workers',type=int,choices=[1,2,3,4],default=1);args=p.parse_args()
    exported=json.loads((args.export/'export.json').read_text());info=json.loads(args.model_info.read_text())
    process=json.loads((args.compile_job/'process.json').read_text());config=json.loads((args.compile_job/'compile.yaml').read_text())
    if process['returncode']!=0:raise ValueError('Compilation must finish successfully before staging')
    if exported['classes']!=CLASSES or sha(args.export/'checkpoint.pt')!=exported['checkpoint_sha256']:
        raise ValueError('Export checkpoint identity/classes differ')
    if sha(args.export/'fcos_selftest6.onnx')!=exported['onnx_sha256']:raise ValueError('Export graph changed')
    graph_sha=sha(config['model_parameters']['onnx_model'])
    if graph_sha!=exported['onnx_sha256']:
        if not args.transform_report:raise ValueError('Transformed graph needs a verified lineage report')
        transformation=json.loads(args.transform_report.read_text())
        if (transformation.get('original_sha256')!=exported['onnx_sha256']or transformation.get('output_sha256')!=graph_sha
                or transformation.get('computation_changed')is not False or transformation.get('maximum_abs_difference')!=0):
            raise ValueError('Unsupported/unverified graph transformation')
    if info['sha256']!=sha(args.model)or info['march']!='nash-m'or len(info['graphs'])!=1:
        raise ValueError('HBM metadata identity/target mismatch')
    graph=info['graphs'][0]
    if any(v['dtype']!='uint8'for v in graph['inputs']):raise ValueError('Expected NV12 byte inputs')
    binding=FcosBinding(dict(inputs=[dict(shape=v['shape'],type=3)for v in graph['inputs']],
        outputs=[dict(name=v['name'],shape=v['shape'])for v in graph['outputs']]),6)
    if binding.input_size!=exported.get('input_size',896):raise ValueError('Actual input geometry differs from the verified export')
    library_manifest=json.loads((args.runtime_bundle/'manifest.json').read_text());library_board=library_manifest['board']
    if not re.fullmatch('/map/conbine_navigation/fcos-binding-[A-Za-z0-9]+',library_board):raise ValueError('Unexpected private runtime location')
    runtime_files={name:digest for name,digest in library_manifest['files'].items()if name.startswith(library_board+'/lib/')or name==library_board+'/tensor_executor.so'}
    ssh=['ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=5','root@192.168.10.100']
    def remote(values,**kw):return subprocess.run(ssh+[shlex.join(list(map(str,values)))],check=True,timeout=60,**kw)
    actual=remote(['sha256sum',*runtime_files],capture_output=True,text=True).stdout
    if {line.split()[1]:line.split()[0]for line in actual.splitlines()}!=runtime_files:raise ValueError('Private runtime checksum mismatch')
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=False)
    board=remote(['mktemp','-d',args.board_root+'/fcos-six-XXXXXXXX'],capture_output=True,text=True).stdout.strip()
    if not re.fullmatch('(?:/map/conbine_navigation|/tmp)/fcos-six-[A-Za-z0-9]+',board):raise ValueError('Unexpected candidate directory')
    subprocess.run(['scp','-q',str(args.model),'root@192.168.10.100:'+board+'/model.hbm'],check=True,timeout=60)
    actual=remote(['sha256sum',board+'/model.hbm'],capture_output=True,text=True).stdout.split()[0]
    if actual!=info['sha256']:raise ValueError('Uploaded HBM checksum mismatch')
    profile=json.loads((ROOT/'config/selftest_fcos.json').read_text())
    profile.update(active_model='trained_selftest6',active_classes={str(i):name for i,name in enumerate(CLASSES)},
        cleaning_classes=CLASSES[:5],training_required=[],class_note='Six learned classes from the pinned float checkpoint; person is never cleaning trash.',
        deployment_stage='candidate_accuracy_not_accepted',deployment=dict(model=board+'/model.hbm',model_sha256=actual,
            model_name=graph['name'],library=library_board+'/tensor_executor.so',library_sha256=runtime_files[library_board+'/tensor_executor.so'],
            runtime_library_path=library_board+'/lib',architecture=exported.get('architecture','official'),strides=list(binding.strides),
            input_size=binding.input_size,
            preprocess_workers=args.preprocess_workers,
            float_input_contract=exported.get('input_contract','raw_yuv444'),compiler_preprocessing=exported.get('runtime_preprocessing'),
            checkpoint_sha256=exported['checkpoint_sha256']))
    (out/'candidate_profile.json').write_text(json.dumps(profile,indent=2))
    report=dict(staged=True,board_directory=board,profile=str(out/'candidate_profile.json'),hbm_sha256=actual,
        source_export=str(args.export.resolve()),source_compile_job=str(args.compile_job.resolve()),model_info_sha256=sha(args.model_info),
        compiled_onnx_sha256=graph_sha,runtime_files=runtime_files,
        scope='Private candidate only. No production profile/current/release changes; no ROS, sensors or motion.')
    (out/'staging.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)


if __name__=='__main__':main()
