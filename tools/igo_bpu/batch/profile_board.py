#!/usr/bin/env python3
"""Read model placement and profile the standalone batch model on J6M."""
import argparse,json,shlex,subprocess
from pathlib import Path
from deploy import remote,SSH
p=argparse.ArgumentParser();p.add_argument('directory',type=Path);a=p.parse_args();root=a.directory.resolve();board=json.loads((root/'board_manifest.json').read_text())['board']
reference='/map/robot_j6m_navigation_20260907/bpu_lab_20260905'
tool=reference+'/vendor/runtime_4_9_2/bin/hrt_model_exec'
prefix=['flock','-n',reference+'/preview_worker.lock','nice','-n','10','env','LD_LIBRARY_PATH='+board+'/lib:/usr/hobot/lib']
with (root/'model_info.log').open('w') as f:remote(prefix+[tool,'model_info','--model_file',board+'/model.hbm'],stdout=f,stderr=subprocess.STDOUT,timeout=30)
with (root/'perf.log').open('w') as f:remote(prefix+[tool,'perf','--model_file',board+'/model.hbm','--input_file',','.join(board+'/input_%d.bin'%i for i in range(4)), '--core_id','1','--thread_num','1','--frame_count','20','--profile_path',board+'/profile'],stdout=f,stderr=subprocess.STDOUT,timeout=120)
subprocess.run(['scp','-qr','root@192.168.10.100:'+board+'/profile',str(root)],check=True,timeout=30)
print(root/'profile')
