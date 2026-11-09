"""Fixed-shape HBIR batch rollout + ordered reference cost (no learned model).

CPU retains exact swept-footprint/unknown-cell/braking collision checks. BPU
handles bounded Ackermann integration, reference-segment matching and geometric
costs. Trigonometry uses tested polynomials on wrapped [-pi,pi] angles, because
native trig operators may become CPU partitions. Numerical limits are validated
against the original double C++ implementation before any production use.

The stepped artifact canonicalizes near-zero v/omega in experiment.py between
calls. The unrolled graph performs the same operation inside the graph. Each
artifact must independently pass numerical and on-board placement validation.
"""
import numpy as np
BATCH=48;SEGMENTS=96;STEPS=21;MODEL='igo_batch_rollout_cost'

def build(ir,hbir,FuncOp,ReturnOp,stepped=False,vector_channels=False,vector_time=False):
 if vector_time and (stepped or not vector_channels):
  raise ValueError('time vectorization requires the full channel-contiguous graph')
 class V:
  def __init__(self,x):self.x=x
  def __add__(a,b):return V(hbir.add(a.x,val(b)))
  def __radd__(a,b):return a+b
  # OE 3.9.1 maps F32 Sub/Abs to native CPU calls. Equivalent Add/Mul/Max
  # stay on the nash-m vector units; verify actual placement in profiling.
  def __sub__(a,b):return V(hbir.add(a.x,hbir.mul(val(b),val(-1.))))
  def __rsub__(a,b):return V(hbir.add(val(b),hbir.mul(a.x,val(-1.))))
  def __mul__(a,b):return V(hbir.mul(a.x,val(b)))
  def __rmul__(a,b):return a*b
  def __neg__(a):return a*(-1.)
  def __lt__(a,b):return V(hbir.less(a.x,val(b)))
  def __gt__(a,b):return V(hbir.greater(a.x,val(b)))
  def __le__(a,b):return V(hbir.less_equal(a.x,val(b)))
  def __ge__(a,b):return V(hbir.greater_equal(a.x,val(b)))
  def eq(a,b):return V(hbir.equal(a.x,val(b)))
 def val(v):return v.x if isinstance(v,V) else np.array(v,np.float32).reshape((1,1,1,-1))
 def field(x,i,dim=3,shape=None):
  shape=list(shape or ir.RankedTensorType(x.x.type).shape);begin=[0]*4;end=shape.copy();begin[dim]=i;end[dim]=i+1
  value=hbir.slice(x.x,begin,end,[1]*4)
  # Keep candidates contiguous in the vector channel axis for VPU arithmetic.
  # External tensor contracts remain identical after the inverse transpose.
  if vector_channels and dim==3 and shape[1]==BATCH:
   value=hbir.transpose(value,[0,3,2,1])
  return V(value)
 def where(c,a,b):return V(hbir.where(c.x,val(a),val(b)))
 def mn(a,b):return V(hbir.min(val(a),val(b)))
 def mx(a,b):return V(hbir.max(val(a),val(b)))
 def clamp(x,a,b):return mx(a,mn(b,x))
 def ab(x):return mx(x,-x)
 def wrap(a):return where(a>np.pi,a-2*np.pi,where(a<(-np.pi),a+2*np.pi,a))
 def sincos(a):
  z=a*a
  sin=a*(1+z*(-1/6+z*(1/120+z*(-1/5040+z*(1/362880+z*(-1/39916800+z/np.float32(6227020800.)))))))
  cos=1+z*(-1/2+z*(1/24+z*(-1/720+z*(1/40320+z*(-1/3628800+z*(1/479001600+z*(-1/87178291200.)))))))
  return sin,cos
 # Only constant reciprocals: no runtime division in the graph.
 V.__truediv__=lambda a,b:a*(1/float(b))
 def sumseg(x):return V(hbir.reduce_sum(x.x,[2],keepDim=True))
 def minseg(x):return V(hbir.reduce_min(x.x,[2],keepDim=True))
 specs=[('controls',[1,BATCH,1 if stepped else 10,2]),('initial_state',[1,BATCH if stepped else 1,1,7 if stepped else 5]),('reference_segments',[1,1,SEGMENTS,10]),('parameters',[1,1,1,24 if stepped else 22])]
 module=ir.Module.create();types=[ir.RankedTensorType.get(s,ir.F32Type.get()) for _,s in specs]
 output=ir.RankedTensorType.get([1,BATCH,1 if stepped else STEPS,8 if stepped else 6],ir.F32Type.get())
 with ir.InsertionPoint(module.body):
  fn=FuncOp(MODEL+('_step' if stepped else ''),ir.FunctionType.get(types,[output]))
  with ir.InsertionPoint(fn.add_entry_block()):
   u,start,ref,p=map(V,fn.entry_block.arguments)
   par=[field(p,i) for i in range(22)]
   radius,fwd,rev,angular,acc,yawacc,period,horizon,knots,direction,reverse,overwrite,pw,hw,progressw,tolerance,yawreq,terminal,gx,gy,gyaw,invradius=par
   lo=where(V(hbir.logical_and((reverse>.5).x,(direction<=0).x)),-rev,0.)
   hi=where(direction>=0,fwd,0.)
   x,y,yaw,v,w=[field(start,i) for i in range(5)]
   # Broadcast initial state to the batch dimension using controls.
   zero=field(field(u,0,2),0)*0.;x=x+zero;y=y+zero;yaw=yaw+zero;v=v+zero;w=w+zero
   rx,ry,dx,dy,invlen,y0,dyaw,arc,length,active=[field(ref,i) for i in range(10)]
   ids=V(hbir.constant(np.arange(SEGMENTS,dtype=np.float32).reshape(1,1,SEGMENTS,1)))
   previous=field(start,5) if stepped else zero;previous_arc=field(start,6) if stepped else zero;steps=[];t=0.
   if vector_time:
    # Integrate dependent v/omega/yaw in order. Batch the independent trig and
    # segment geometry over time; reference-cursor selection remains ordered.
    def stack(xs):return V(hbir.concat([q.x for q in xs],0))
    def at(x,k):return field(x,k,0)
    vs=[];ws=[];oldvs=[];yaws=[];mids=[]
    durations=np.r_[.1,np.full(19,.2),.1].astype(np.float32)
    for k in range(STEPS):
     if k:
      v=where(ab(v)<1e-7,0.,v);w=where(ab(w)<1e-7,0.,w)
     dt=float(durations[k]);f=t/(4./9);a=min(int(f),9);b=min(a+1,9);fraction=f-a
     ua=field(u,a,2);ub=field(u,b,2)
     uv=field(ua,0)*(1-fraction)+field(ub,0)*fraction
     curvature=field(ua,1)*(1-fraction)+field(ub,1)*fraction
     uv=clamp(uv,lo,hi);uv=where(v*uv<0,0.,uv)
     nv=clamp(uv,v-acc*dt,v+acc*dt)
     minimum_speed=radius*mx(0.,ab(w)-yawacc*dt)
     adjusted=where(v<0,-mn(ab(v),minimum_speed),mn(ab(v),minimum_speed))
     nv=where(V(hbir.logical_and((ab(nv)<minimum_speed).x,(ab(v)>1e-9).x)),adjusted,nv)
     limit=mn(angular,ab(nv)*invradius)
     nw=clamp(nv*clamp(curvature,-invradius,invradius),-limit,limit)
     nw=clamp(nw,w-yawacc*dt,w+yawacc*dt);nw=clamp(nw,-limit,limit)
     mids.append(wrap(yaw+nw*(.5*dt)))
     yaw=wrap(yaw+nw*dt)
     oldvs.append(v);vs.append(nv);ws.append(nw);yaws.append(yaw)
     v,w=nv,nw
     # Match original Python interpolation constants exactly (not F32 t).
     t+=(.1 if k in (0,STEPS-1) else .2)
    allv,allw,allyaw=stack(vs),stack(ws),stack(yaws)
    dtv=V(hbir.constant(durations.reshape(STEPS,1,1,1)))
    sn,cs=sincos(stack(mids));incx=allv*cs*dtv;incy=allv*sn*dtv
    xs=[];ys=[]
    for k in range(STEPS):
     x=x+at(incx,k);y=y+at(incy,k);xs.append(x);ys.append(y)
    allx,ally=stack(xs),stack(ys)
    proj=clamp(((allx-rx)*dx+(ally-ry)*dy)*invlen,0.,1.)
    ex=allx-rx-proj*dx;ey=ally-ry-proj*dy;distance=ex*ex+ey*ey
    closest_steps=[];reference_yaws=[]
    for k in range(STEPS):
     allowed=V(hbir.logical_and((ids>=previous).x,(arc-previous_arc<=2.).x))
     allowed=V(hbir.logical_and(allowed.x,(active>.5).x))
     masked=where(allowed,at(distance,k),1e6);closest=minseg(masked)
     chosen=minseg(where(masked.eq(closest),ids,1e4));mask=where(ids.eq(chosen),1.,0.)
     pk=at(proj,k)
     reference_yaws.append(sumseg((y0+pk*dyaw)*mask));closest_steps.append(closest)
     if k==STEPS-1:progress=sumseg((arc+pk*length)*mask)
     previous=chosen;previous_arc=sumseg(arc*mask)
    heading=wrap(allyaw-stack(reference_yaws))
    heading=wrap(heading+where(V(hbir.logical_and((overwrite>.5).x,(allv<0).x)),np.pi,0.))
    costs=dtv*(pw*stack(closest_steps)+hw*heading*heading+.04*allw*allw+.02*(allv-stack(oldvs))*(allv-stack(oldvs)))
    d2=(x-gx)*(x-gx)+(y-gy)*(y-gy);da=wrap(yaw-gyaw)
    goal=7*d2+where(yawreq>.5,3*da*da,0.)+where(d2<tolerance*tolerance,2*v*v,0.)
    final=-progressw*progress+where(terminal>.5,goal,0.)
    last=V(hbir.constant(np.r_[np.zeros(STEPS-1),1.].astype(np.float32).reshape(STEPS,1,1,1)))
    costs=costs+last*final
    joined=hbir.concat([q.x for q in (allx,ally,allyaw,allv,allw,costs)],1)
    ReturnOp([hbir.transpose(joined,[2,3,0,1])])
    return module,specs
   for k in range(1 if stepped else STEPS):
    if not stepped and k:
     # Match the validated stepped adapter, without a host round trip. Keep
     # raw state in each output; only canonicalize the next integration input.
     v=where(ab(v)<1e-7,0.,v);w=where(ab(w)<1e-7,0.,w)
    dt=field(p,22) if stepped else (.1 if k in (0,STEPS-1) else .2)
    if stepped:uv=field(u,0);curvature=field(u,1)
    else:
     f=t/(4./9);a=min(int(f),9);b=min(a+1,9);fraction=f-a
     ua=field(u,a,2);ub=field(u,b,2)
     uv=field(ua,0)*(1-fraction)+field(ub,0)*fraction
     curvature=field(ua,1)*(1-fraction)+field(ub,1)*fraction
    uv=clamp(uv,lo,hi);uv=where(v*uv<0,0.,uv)
    nv=clamp(uv,v-acc*dt,v+acc*dt)
    minimum_speed=radius*mx(0.,ab(w)-yawacc*dt)
    adjusted=where(v<0,-mn(ab(v),minimum_speed),mn(ab(v),minimum_speed))
    nv=where(V(hbir.logical_and((ab(nv)<minimum_speed).x,(ab(v)>1e-9).x)),adjusted,nv)
    limit=mn(angular,ab(nv)*invradius)
    nw=clamp(nv*clamp(curvature,-invradius,invradius),-limit,limit)
    nw=clamp(nw,w-yawacc*dt,w+yawacc*dt);nw=clamp(nw,-limit,limit)
    mid=wrap(yaw+nw*(.5*dt));sn,cs=sincos(mid)
    nx=x+nv*cs*dt;ny=y+nv*sn*dt;nyaw=wrap(yaw+nw*dt)
    proj=clamp(((nx-rx)*dx+(ny-ry)*dy)*invlen,0.,1.)
    ex=nx-rx-proj*dx;ey=ny-ry-proj*dy;distance=ex*ex+ey*ey
    allowed=V(hbir.logical_and((ids>=previous).x,(arc-previous_arc<=2.).x))
    allowed=V(hbir.logical_and(allowed.x,(active>.5).x))
    masked=where(allowed,distance,1e6);closest=minseg(masked)
    chosen=minseg(where(masked.eq(closest),ids,1e4));mask=where(ids.eq(chosen),1.,0.)
    reference_yaw=sumseg((y0+proj*dyaw)*mask)
    progress=sumseg((arc+proj*length)*mask);previous=chosen;previous_arc=sumseg(arc*mask)
    heading=wrap(nyaw-reference_yaw)
    heading=wrap(heading+where(V(hbir.logical_and((overwrite>.5).x,(nv<0).x)),np.pi,0.))
    cost=dt*(pw*closest+hw*heading*heading+.04*nw*nw+.02*(nv-v)*(nv-v))
    if stepped or k==STEPS-1:
     d2=(nx-gx)*(nx-gx)+(ny-gy)*(ny-gy);da=wrap(nyaw-gyaw)
     goal=7*d2+where(yawreq>.5,3*da*da,0.)+where(d2<tolerance*tolerance,2*nv*nv,0.)
     final=-progressw*progress+where(terminal>.5,goal,0.)
     cost=cost+(where(field(p,23)>.5,final,0.) if stepped else final)
    components=(nx,ny,nyaw,nv,nw,cost,previous,previous_arc) if stepped else (nx,ny,nyaw,nv,nw,cost)
    joined=hbir.concat([q.x for q in components],1 if vector_channels else 3)
    steps.append(hbir.transpose(joined,[0,3,2,1]) if vector_channels else joined)
    x,y,yaw,v,w=nx,ny,nyaw,nv,nw
    if not stepped:t+=dt
   ReturnOp([hbir.concat(steps,2)])
 return module,specs

def pack(controls,robot,reference,p,terminal):
 if controls.shape!=(BATCH,20) or len(reference)<2 or len(reference)>SEGMENTS+1:
  raise ValueError('batch graph requires 48 samples, 10 knots, 2..97 reference points')
 if abs(p[6]-.1)>1e-8 or abs(p[7]-4)>1e-8 or p[8]!=10:
  raise ValueError('graph compiled for period=.1/horizon=4/knots=10')
 state=robot.astype(np.float32).copy();state[:2]=0
 ref=reference.copy();ref[:,:2]-=robot[:2]
 delta=np.diff(ref[:,:2],axis=0);length=np.linalg.norm(delta,axis=1);arc=np.r_[0.,np.cumsum(length)]
 dyaw=np.arctan2(np.sin(np.diff(ref[:,2])),np.cos(np.diff(ref[:,2])))
 segments=np.zeros((SEGMENTS,10),np.float32);n=len(delta)
 segments[:n]=np.column_stack([ref[:-1,:2],delta,1/(length**2+1e-15),ref[:-1,2],dyaw,arc[:-1],length,np.ones(n)])
 params=np.r_[p,float(terminal),ref[-1],1/p[0]].astype(np.float32)
 return [controls.astype(np.float32).reshape(1,BATCH,10,2),state.reshape(1,1,1,5),segments.reshape(1,1,SEGMENTS,10),params.reshape(1,1,1,22)]
