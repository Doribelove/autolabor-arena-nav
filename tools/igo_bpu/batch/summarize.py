#!/usr/bin/env python3
"""Summarize measured full solves and frozen-input trajectories, not vehicle runs."""
import argparse,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from bridge import recorded,synthetic

def main():
 p=argparse.ArgumentParser();p.add_argument('directory',type=Path);a=p.parse_args();root=a.directory
 cpu=json.loads((root/'cpu_result.json').read_text());bpu=json.loads((root/'bpu_result.json').read_text())
 rows=[r for c in bpu['cases'] for r in c['pairs'] if r['cpu']['evaluations']]
 t=np.sum([r['profile']['profile_ms'][:3] for r in cpu['cases'] if r['baseline']['evaluations']],axis=0)
 fig,ax=plt.subplots(1,2,figsize=(11,4),constrained_layout=True)
 ax[0].boxplot([[r[k]['solve_ms'] for r in rows] for k in ['cpu','bpu']],labels=['Original C++ CPU','BPU batch + CPU geometry'],showfliers=True)
 ax[0].set(ylabel='Complete optimizer solve (ms)',title='J6M, identical frozen inputs and random seeds');ax[0].grid(axis='y',alpha=.3)
 ax[1].bar(['Kinematics','Reference match','Swept footprint'],t/t.sum()*100,color=['#4d79c7','#43a685','#e89742'])
 ax[1].set(ylabel='% of three instrumented components',title='CPU component profile (separate run)');ax[1].grid(axis='y',alpha=.3)
 fig.savefig(root/'latency_comparison.png',dpi=160);plt.close(fig)
 source=root.parent/'igo_bpu_20261107/replay_inputs'
 cases={c['name']:c for c in synthetic()};cases.update({f.stem:recorded(f) for f in source.glob('snapshot_*.npz')})
 fig,axes=plt.subplots(1,2,figsize=(12,5),constrained_layout=True)
 for ax,name in zip(axes,['detour','snapshot_000']):
  c=cases[name];row=next(v for v in bpu['cases'] if v['name']==name)['pairs'][0]
  g=c['cells'];res,x0,y0=c['geometry'];height,width=g.shape
  ax.imshow(g,origin='lower',extent=[x0,x0+width*res,y0,y0+height*res],cmap='Greys',vmin=0,vmax=255,alpha=.45)
  ref=c['reference'];ax.plot(ref[:,0],ref[:,1],'--',color='#668bc2',label='Frozen global reference')
  for k,color in [('cpu','#00995e'),('bpu','#f07b30')]:
   trace=np.array(row[k]['trajectory'])
   if len(trace):ax.plot(trace[:,0],trace[:,1],color=color,linewidth=2,label=k.upper()+' prediction')
  r=c['robot'];ax.scatter(*r[:2],c='red',s=30,label='Recorded start')
  ax.set(xlim=(r[0]-2,r[0]+5),ylim=(r[1]-3,r[1]+3),xlabel='map x (m)',ylabel='map y (m)',title=name+' | predicted horizon, not driven route');ax.set_aspect('equal');ax.legend(fontsize=8);ax.grid(alpha=.25)
 fig.savefig(root/'prediction_comparison.png',dpi=160);plt.close(fig)
 summary={k:bpu[k] for k in ['accuracy_passed','kinematic_constraints_passed','accuracy_limits','full_solve_ms','validity_mismatches','max_command_delta','batch_call_ms','calls','device_submissions','stepped','state_zero_canonicalization','vehicle','model_sha256']}
 summary['maximum_numeric_error']={k:max(e[k] for e in bpu['accuracy']) for k in bpu['accuracy_limits']}
 if 'canonical_accuracy_passed' in bpu:
  summary['canonical_accuracy_passed']=bpu['canonical_accuracy_passed']
  summary['maximum_canonical_error']={k:max(e['canonical_error'][k] for e in bpu['accuracy']) for k in bpu['accuracy_limits']}
  summary['failed_original_oracle_cases']=[i for i,e in enumerate(bpu['accuracy']) if any(e[k]>v for k,v in bpu['accuracy_limits'].items())]
  summary['canonical_oracle_is_diagnostic_only']=True
 summary['immediate_return_inputs']=sum(c['pairs'][0]['cpu']['evaluations']==0 for c in bpu['cases'])
 path_deltas=[];length_mismatches=0
 for c in bpu['cases']:
  for pair in c['pairs']:
   x=np.asarray(pair['cpu']['trajectory']);y=np.asarray(pair['bpu']['trajectory'])
   if x.shape!=y.shape:length_mismatches+=1
   elif x.size:path_deltas.append(float(np.linalg.norm(x[:,:2]-y[:,:2],axis=1).max()))
 summary['selected_path_length_mismatches']=length_mismatches
 summary['maximum_selected_path_difference_m']=max(path_deltas,default=0.)
 summary['cpu_profile_fraction']=(t/t.sum()).tolist();summary['input_cases']=len(bpu['cases']);summary['measured_solves']=len(rows);summary['actual_motion']=False;summary['production_integrated']=False
 (root/'summary.json').write_text(json.dumps(summary,indent=2)+'\n');print(json.dumps(summary,indent=2))
if __name__=='__main__':main()
