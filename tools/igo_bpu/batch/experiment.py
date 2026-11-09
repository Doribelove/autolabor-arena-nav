#!/usr/bin/env python3
"""J6M standalone experiments; no ROS, navigation commands, or device control."""
import argparse,ctypes as C,hashlib,json,time,traceback
from pathlib import Path
import numpy as np
from bridge import Bridge,D,recorded,synthetic
from graph import pack,MODEL

def stats(xs):
 return {k:float(np.percentile(xs,q)) for k,q in [('p50',50),('p95',95),('max',100)]} if xs else {}
def main():
 p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--phase',choices=['cpu','bpu'],required=True);p.add_argument('--stepped',action='store_true');p.add_argument('--extended-audit',action='store_true');a=p.parse_args();root=a.root
 base=Bridge(root/'igo_original.so');hybrid=Bridge(root/'igo_bridge.so');profile=Bridge(root/'igo_profile.so')
 cases=synthetic()+[recorded(f) for f in sorted((root/'inputs').glob('snapshot_*.npz'))]
 report={'phase':a.phase,'hardware_control':False,'ros_used':False,'profile_order':['advance','nearest_reference','swept_footprint','batch_callback','final_exact_recheck'],'cases':[]}
 if a.phase=='cpu':
  for c in cases:
   x=base.solve(c);y=hybrid.solve(c);z=profile.solve(c)
   for k in ['valid','v','omega','cost','evaluations','trajectory']:assert x[k]==y[k],(c['name'],k,x[k],y[k])
   report['cases'].append({'name':c['name'],'baseline':x,'profile':z,'unmodified_cpu_equivalent':True})
  (root/'cpu_result.json').write_text(json.dumps(report,indent=2)+'\n');print('CPU cases:',len(cases), 'feasible:',sum(r['baseline']['valid'] for r in report['cases']),flush=True);return
 from native_tensor import TensorEngine
 engine=TensorEngine(root/'tensor_executor.so',root/'model.hbm',MODEL+('_step' if a.stepped else ''),hashlib.sha256((root/'model.hbm').read_bytes()).hexdigest())
 report['model_metadata']=engine.metadata
 report['model_sha256']=engine.model_sha256
 report['load_ms']=engine.load_ms
 calls=[];errors=[];failure=[]
 def evaluate(u,r,ref,params,terminal,audit=False):
  start=time.perf_counter();inputs=pack(u,r,ref,params,terminal)
  if audit and not calls and not a.stepped:
   for i,value in enumerate(inputs):value.tofile(root/('input_%d.bin'%i))
  packed=time.perf_counter()
  if not a.stepped:
   outputs,timing=engine.infer(inputs,timeout_ms=8000)
   out=outputs[0].reshape(len(u),21,6).astype(np.float64)
  else:
   state=np.zeros((1,len(u),1,7),np.float32);state[:,:,:,:5]=inputs[1]
   par=np.zeros((1,1,1,24),np.float32);par[:,:,:,:22]=inputs[3]
   out=np.zeros((len(u),21,6),np.float64);timing={'input_copy_ms':0.,'vendor_infer_ms':0.,'output_copy_ms':0.};t=0.
   controls=u.reshape(len(u),10,2)
   for k in range(21):
    dt=.1 if k in (0,20) else .2;f=t/(4./9);ia=min(int(f),9);ib=min(ia+1,9);q=f-ia
    interpolated=((1-q)*controls[:,ia]+q*controls[:,ib]).astype(np.float32).reshape(1,len(u),1,2)
    par[:,:,:,22]=dt;par[:,:,:,23]=int(k==20)
    step_inputs=[interpolated,state,inputs[2],par]
    if audit and not calls and k==0:
     for i,value in enumerate(step_inputs):value.tofile(root/('input_%d.bin'%i))
    values,part=engine.infer(step_inputs,timeout_ms=8000);v=values[0]
    for key in timing:timing[key]+=part[key]
    out[:,k]=v[0,:,0,:6];state[:,:,:,:5]=v[:,:,:,:5];state[:,:,:,5:]=v[:,:,:,6:]
    # Float32 subtraction can leave e.g. 7.45e-9 at a mathematical stop.
    # Feeding that sign into the next gear-change comparison postpones reverse
    # by an entire .2 s step. Canonicalize representation-level zero in the
    # experiment state only; never filter a ROS/actuator command. Keep raw BPU
    # outputs in the accuracy report and use original CPU rollout for selection.
    state[:,:,:,3:5][np.abs(state[:,:,:,3:5])<1e-7]=0.
    t+=dt
  out[:,:,:2]+=r[None,None,:2]
  elapsed=1000*(time.perf_counter()-start)
  calls.append(dict(timing,packing_ms=1000*(packed-start),complete_ms=elapsed))
  if audit:
   exact=base.oracle(u,r,ref,params,terminal)
   d=np.abs(out-exact);d[:,:,2]=np.abs(np.arctan2(np.sin(out[:,:,2]-exact[:,:,2]),np.cos(out[:,:,2]-exact[:,:,2])))
   velocities=np.concatenate([np.broadcast_to(r[None,None,3:5],(len(u),1,2)),out[:,:,3:5]],axis=1)
   dv=np.diff(velocities[:,:,0],axis=1);dw=np.diff(velocities[:,:,1],axis=1);dt=np.r_[.1,np.full(19,.2),.1][None,:]
   constraints=dict(radius_excess=float(np.maximum(0,np.abs(out[:,:,4])-np.abs(out[:,:,3])/params[0]).max()),
       linear_acceleration_excess=float(np.maximum(0,np.abs(dv)-params[4]*dt).max()),
       angular_acceleration_excess=float(np.maximum(0,np.abs(dw)-params[5]*dt).max()),
       forward_speed_excess=float(np.maximum(0,out[:,:,3]-params[1]).max()),
       reverse_speed_excess=float(np.maximum(0,-out[:,:,3]-params[2]).max()),
       angular_speed_excess=float(np.maximum(0,np.abs(out[:,:,4])-params[3]).max()),
       zero_speed_spin=float(np.max(np.where(np.abs(out[:,:,3])<1e-6,np.abs(out[:,:,4]),0.))),
       zero_crossings_skipped=int(np.sum(velocities[:,1:,0]*velocities[:,:-1,0]<-1e-8)))
   err=dict(position_m=float(np.linalg.norm(d[:,:,:2],axis=2).max()),yaw_rad=float(d[:,:,2].max()),speed=float(d[:,:,3].max()),omega=float(d[:,:,4].max()),step_cost=float(d[:,:,5].max()),total_cost=float(np.abs(out[:,:,5].sum(1)-exact[:,:,5].sum(1)).max()),constraints=constraints)
   if a.extended_audit:
    from check_graph import numeric_error
    err['canonical_error']=numeric_error(out,base.oracle(u,r,ref,params,terminal,True))
   errors.append(err)
  return out
 def callback(up,n,rp,refp,nr,pp,terminal,dst):
  try:
   u=np.ctypeslib.as_array(up,shape=(n*20,)).reshape(n,20);r=np.ctypeslib.as_array(rp,shape=(5,));ref=np.ctypeslib.as_array(refp,shape=(nr*3,)).reshape(nr,3);params=np.ctypeslib.as_array(pp,shape=(17,))
   out=evaluate(u,r,ref,params,terminal)
   np.ctypeslib.as_array(dst,shape=(n*21*6,))[:]=out.ravel();return 0
  except Exception as e:failure.append(str(e));traceback.print_exc();return 1
 try:
  rng=np.random.default_rng(20261107)
  params=np.array([1.35,.8,.3,.6,2.,.5,.1,4.,10.,0.,1.,0.,5.,1.,5.,.5,1.])
  # Boundary yaw, curved braking, reversing cusp, two direction modes and terminal costs.
  for caseid in range(24 if a.extended_audit else 12):
   c=cases[caseid%4];r=c['robot'].copy();ref=c['reference'].copy();pa=params.copy()
   r[2]=[0.,np.pi-.001,-np.pi+.001][caseid%3];r[3]=[0.,.7,-.25,.02][caseid%4];r[4]=r[3]*.6
   if caseid>=12:
    ref[:,1]=.4*np.sin(ref[:,0]*1.7)
    ref[:-1,2]=np.arctan2(np.diff(ref[:,1]),np.diff(ref[:,0]));ref[-1,2]=ref[-2,2]
    ref[:,:2]+=[123.,-87.];r[:2]+=[123.,-87.]
   pa[9]=[0,1,-1][caseid%3];pa[11]=caseid%2
   controls=rng.normal(size=(48,10,2))*[.5,.5];controls[:,:,0]+=.2
   if caseid==0:controls[:]=0
   evaluate(np.ascontiguousarray(controls.reshape(48,20)),r,ref,pa,caseid%2,True)
  report['accuracy']=errors;report['accuracy_limits']={'position_m':.02,'yaw_rad':.01,'speed':.005,'omega':.005,'total_cost':.2}
  report['accuracy_passed']=all(all(e[k]<=v for k,v in report['accuracy_limits'].items()) for e in errors)
  if a.extended_audit:
   report['canonical_accuracy_passed']=all(all(e['canonical_error'][k]<=v for k,v in report['accuracy_limits'].items()) for e in errors)
  report['kinematic_constraints_passed']=all(e['constraints']['zero_crossings_skipped']==0 and all(v<=1e-4 for k,v in e['constraints'].items() if k!='zero_crossings_skipped') for e in errors)
  # Always report measurements; never silently loosen a failed numeric bound.
  if not report['accuracy_passed']:
   print('Batch accuracy failed; full solver remains experimental',flush=True)
  for c in cases:
   row={'name':c['name'],'pairs':[]}
   for seed in [17,51,1027]:
    # Alternate order between seeds to reduce temperature/order bias.
    if seed==51:y=hybrid.solve(c,callback,seed);x=base.solve(c,seed=seed)
    else:x=base.solve(c,seed=seed);y=hybrid.solve(c,callback,seed)
    row['pairs'].append({'seed':seed,'cpu':x,'bpu':y,'validity_equal':x['valid']==y['valid'],'command_delta':[y['v']-x['v'],y['omega']-x['omega']]})
   report['cases'].append(row)
   print(c['name'],row['pairs'][0]['cpu']['valid'],round(row['pairs'][0]['cpu']['solve_ms'],2),round(row['pairs'][0]['bpu']['solve_ms'],2),flush=True)
  valid=[p for c in report['cases'] for p in c['pairs'] if p['cpu']['evaluations']>0]
  report['full_solve_ms']={'cpu':stats([p['cpu']['solve_ms'] for p in valid]),'bpu':stats([p['bpu']['solve_ms'] for p in valid])}
  report['validity_mismatches']=sum(not p['validity_equal'] for c in report['cases'] for p in c['pairs'])
  report['max_command_delta']=np.max(np.abs([p['command_delta'] for c in report['cases'] for p in c['pairs']]),axis=0).tolist()
  report['batch_call_ms']={k:stats([v[k] for v in calls]) for k in calls[0]}
  report['calls']=len(calls);report['device_submissions']=len(calls)*(21 if a.stepped else 1);report['stepped']=a.stepped;report['state_zero_canonicalization']=1e-7;report['state_zero_location']='host between steps' if a.stepped else 'inside fused graph';report['extended_audit']=a.extended_audit;report['cpu_original_source']='core.cpp unchanged; no timing instrumentation';report['production_integrated']=False
  report['vehicle']={'wheelbase_m':.65,'minimum_radius_m':1.35,'physical_footprint_m':{'front':1.22,'rear':.52,'left':.4,'right':.4},'padding_m':.1,'forward_limit_m_s':.8,'reverse_limit_m_s':.3,'linear_acceleration_m_s2':2.,'angular_acceleration_rad_s2':.5,'swept_polygon_check':'original C++ including full stopping tail'}
 finally:
  report['callback_errors']=failure
  (root/'bpu_result.json').write_text(json.dumps(report,indent=2)+'\n');engine.close()
 print(json.dumps({k:report.get(k) for k in ['accuracy_passed','full_solve_ms','validity_mismatches','max_command_delta','batch_call_ms','calls']}),flush=True)
if __name__=='__main__':main()
