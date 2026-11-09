"""No ROS imports: coherent recorded costmaps into the actual C++ IGO solver."""
import ctypes as C
from pathlib import Path
import numpy as np
D=C.POINTER(C.c_double);I=C.c_int
Callback=C.CFUNCTYPE(I,D,I,D,D,I,D,I,D)
class Bridge:
 def __init__(self,path):
  self.lib=C.CDLL(str(Path(path).resolve()))
  self.lib.igo_solve.argtypes=[D,D,I,C.POINTER(C.c_ubyte),I,I,D,D,I,C.c_uint,Callback,D,D,D,C.POINTER(C.c_uint)]
  self.lib.igo_solve.restype=I
  self.lib.igo_rollout_reference.argtypes=[D,I,D,D,I,D,I,D]
  if hasattr(self.lib,'igo_rollout_reference_canonical'):
   self.lib.igo_rollout_reference_canonical.argtypes=[D,I,D,D,I,D,I,D]
 def solve(self,case,callback=None,seed=17,samples=48):
  robot,ref,g,geo=(case[k] for k in ('robot','reference','cells','geometry'))
  config=np.array([case.get('direction',0),case.get('overwrite',True),samples],np.float64)
  out=np.zeros(7);trace=np.zeros((100,5));timing=np.zeros(8);counts=np.zeros(8,np.uint32)
  cb=Callback(callback) if callback else Callback()
  r=self.lib.igo_solve(robot.ctypes.data_as(D),ref.ctypes.data_as(D),len(ref),g.ctypes.data_as(C.POINTER(C.c_ubyte)),
      g.shape[1],g.shape[0],geo.ctypes.data_as(D),config.ctypes.data_as(D),case['terminal'],seed,cb,out.ctypes.data_as(D),
      trace.ctypes.data_as(D),timing.ctypes.data_as(D),counts.ctypes.data_as(C.POINTER(C.c_uint)))
  if r:raise RuntimeError('C++ solve failed')
  return dict(valid=bool(out[0]),v=float(out[1]),omega=float(out[2]),cost=float(out[3]),solve_ms=float(out[4]),
      evaluations=int(out[5]),trajectory=trace[:int(out[6])].tolist(),profile_ms=timing.tolist(),profile_calls=counts.tolist())
 def oracle(self,u,robot,ref,p,terminal,canonical_zero=False):
  out=np.empty((len(u),21,6),np.float64)
  fn=self.lib.igo_rollout_reference_canonical if canonical_zero else self.lib.igo_rollout_reference
  fn(u.ctypes.data_as(D),len(u),robot.ctypes.data_as(D),ref.ctypes.data_as(D),len(ref),p.ctypes.data_as(D),terminal,out.ctypes.data_as(D))
  return out

def recorded(path):
 a=np.load(path);r=a['robot'].copy();ref=a['reference'].copy();g=a['occupancy'];geo=a['grid_geometry'].copy()
 # Inverse ROS costmap publication lookup: values 1..98 are lossy intervals.
 # Use conservative upper bound consistently for both backends; 99 ->253,
 # 100 ->254, -1 ->255. Never treat unknown as free.
 c=np.zeros(g.shape,np.uint8);positive=(g>0)&(g<99)
 c[positive]=np.minimum(252,np.ceil(g[positive]*251/97)).astype(np.uint8)
 c[g==99]=253;c[g>=100]=254;c[g<0]=255
 # Mirror production cursor/lookahead extraction for a fresh frozen reference.
 arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(ref[:,:2],axis=0),axis=1))]
 eligible=np.flatnonzero(arc<=6.)
 nearest=eligible[np.argmin(np.linalg.norm(ref[eligible,:2]-r[:2],axis=1))]
 end=min(len(ref)-1,int(np.searchsorted(arc,arc[nearest]+4.)))
 terminal=end==len(ref)-1;ref=ref[nearest:end+1].copy()
 for j in range(len(ref)-1):
  dx,dy=ref[j+1,:2]-ref[j,:2]
  if np.hypot(dx,dy)>1e-6:ref[j,2]=np.arctan2(dy,dx)
 return dict(name=Path(path).stem,robot=np.ascontiguousarray(r),reference=np.ascontiguousarray(ref),cells=c,geometry=geo,terminal=terminal)

def synthetic():
 cases=[]
 for name,gear,obstacle in [('forward',1,False),('reverse',-1,False),('detour',1,True),('blocked',1,True)]:
  g=np.zeros((240,240),np.uint8);geo=np.array([.1,-12.,-12.]);ref=np.zeros((81,3));ref[:,0]=np.linspace(0,4*gear,81)
  if obstacle:
   y,x=np.mgrid[:240,:240];wx=-12+(x+.5)*.1;wy=-12+(y+.5)*.1
   dx=np.maximum(0,np.abs(wx-(3.7 if name=='detour' else 1.6))-.2);dy=np.maximum(0,np.abs(wy)-(.2 if name=='detour' else 2.))
   d=np.hypot(dx,dy);m=d<1.;g[m]=(220*np.exp(-3*d[m])).astype(np.uint8);g[d==0]=254
  cases.append(dict(name=name,robot=np.zeros(5),reference=ref,cells=g,geometry=geo,terminal=False,overwrite=False))
 # Constraint regressions: an obstacle under the front attachment, an unknown
 # cell inside its polygon, a corridor narrower than the padded chassis, and
 # a wall inside the moving vehicle's stopping continuation.
 for name in ['front_attachment','unknown_inside','too_narrow','braking_wall']:
  g=np.zeros((240,240),np.uint8);geo=np.array([.1,-12.,-12.]);ref=np.zeros((81,3));ref[:,0]=np.linspace(0,4,81)
  y,x=np.mgrid[:240,:240];wx=-12+(x+.5)*.1;wy=-12+(y+.5)*.1
  robot=np.zeros(5)
  if name in ('front_attachment','unknown_inside'):
   g[(wx>.85)&(wx<.96)&(wy>.15)&(wy<.26)]=255 if name=='unknown_inside' else 254
  elif name=='too_narrow':g[(wx>1.5)&(wx<4)&(np.abs(wy)>.4)]=254
  else:g[(wx>1.35)&(wx<1.5)&(np.abs(wy)<2)]=254;robot[3]=.8
  cases.append(dict(name=name,robot=robot,reference=ref,cells=g,geometry=geo,terminal=False,overwrite=False))
 return cases
