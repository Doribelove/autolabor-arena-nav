#!/usr/bin/env python3
"""Upload to a private J6M experiment directory; never alter its live release."""
import argparse,hashlib,json,shlex,subprocess
from pathlib import Path
ROOT=Path(__file__).resolve().parents[3]
SSH=['ssh','-T','-o','BatchMode=yes','-o','ConnectTimeout=5','root@192.168.10.100']
def remote(args,**kw):return subprocess.run(SSH+[shlex.join(list(map(str,args)))],check=True,**kw)
def main():
 p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);p.add_argument('--phase',choices=['cpu','bpu'],required=True);p.add_argument('--compiled',default='compiled_bpu');p.add_argument('--stepped',action='store_true');p.add_argument('--extended-audit',action='store_true');a=p.parse_args();out=a.output.resolve();manifest=out/'board_manifest.json'
 if manifest.exists():m=json.loads(manifest.read_text());board=m['board']
 else:
  board=remote(['mktemp','-d','/map/conbine_navigation/igo-batch-XXXXXXXX'],capture_output=True,text=True,timeout=10).stdout.strip();m={'board':board,'files':{}}
  remote(['mkdir',board+'/inputs',board+'/lib'],timeout=10)
 files={board+'/'+p.name:p for p in Path(__file__).parent.glob('*.py')}
 files.update({board+'/'+p.name:p for p in (out/'build').glob('*.so')})
 files.update({board+'/inputs/'+p.name:p for p in (ROOT/'validation/igo_bpu_20261107/replay_inputs').glob('snapshot_*.npz')})
 files[board+'/native_tensor.py']=ROOT/'distribution/j6m_bpu_navigation/tools/native_tensor.py'
 files[board+'/tensor_executor.so']=ROOT/'validation/igo_bpu_20261107/cost_board_retry/tensor_executor.so'
 deps=ROOT/'runtime/oe391_20261101/horizon_j6_open_explorer_v3.9.1-py310_20260821/samples/ucp_tutorial/deps_aarch64/ucp/lib'
 for name in ('libdnn.so','libhbrt4.so','libhbucp.so','libhb_arm_rpc.so','libhbtl.so','libhlog_wrapper.so','libperfetto_sdk.so'):files[board+'/lib/'+name]=deps/name
 if a.phase=='bpu':files[board+'/model.hbm']=out/a.compiled/'model.hbm'
 for target,f in files.items():
  sha=hashlib.sha256(f.read_bytes()).hexdigest()
  if m['files'].get(target)!=sha:
   subprocess.run(['scp','-q',str(f),'root@192.168.10.100:'+target],check=True,timeout=60);m['files'][target]=sha
 manifest.write_text(json.dumps(m,indent=2)+'\n')
 hashes=remote(['sha256sum',*files],capture_output=True,text=True,timeout=15).stdout
 for line in hashes.splitlines():sha,target=line.split();assert sha==m['files'][target]
 prefix=['nice','-n','10','env','OPENBLAS_NUM_THREADS=1','OMP_NUM_THREADS=1','PYTHONDONTWRITEBYTECODE=1',
  'PYTHONPATH='+board+':/map/robot_j6m_navigation_20260907/bpu_lab_20260905/vendor/python311',
  'LD_LIBRARY_PATH='+board+'/lib:/usr/hobot/lib']
 if a.phase=='bpu':prefix=['flock','-n','/map/robot_j6m_navigation_20260907/bpu_lab_20260905/preview_worker.lock']+prefix
 with (out/(a.phase+'_board.log')).open('w') as log:
  result=subprocess.run(SSH+[shlex.join(prefix+['python3',board+'/experiment.py','--root',board,'--phase',a.phase]+(['--stepped'] if a.stepped else [])+(['--extended-audit'] if a.extended_audit else []))],stdout=log,stderr=subprocess.STDOUT,timeout=600)
 subprocess.run(['scp','-q','root@192.168.10.100:'+board+'/'+a.phase+'_result.json',str(out)],check=True,timeout=20)
 if result.returncode:raise RuntimeError('Board experiment failed; see log')
 print(board,flush=True)
if __name__=='__main__':main()
