#!/usr/bin/env python3
"""Build an isolated evaluation bridge from the exact current C++ optimizer.

Source transformations are deliberately asserted and recorded, and never write
into the production source/build. ROS, velocity publishers and devices absent.
"""
import argparse, hashlib, json, subprocess
from pathlib import Path
ROOT=Path(__file__).resolve().parents[3]
def main():
 p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args();o=a.output.resolve();o.mkdir(parents=True,exist_ok=True)
 original=(ROOT/'src/navigation_arena/igo_local_planner/src/core.cpp').read_text();s=original
 def replace(old,new):
  nonlocal s
  assert s.count(old)==1,(old,s.count(old));s=s.replace(old,new)
 support='''namespace igo_local_planner {
namespace experiment {
using Callback=int(*)(const double*,int,const double*,const double*,int,const double*,int,double*);
thread_local Callback callback=nullptr;
thread_local double timing[8]={};
thread_local unsigned counts[8]={};
thread_local const double* prediction=nullptr;
struct Timer {
#ifdef IGO_BATCH_PROFILE
 int i;std::chrono::steady_clock::time_point begin;
 Timer(int n):i(n),begin(std::chrono::steady_clock::now()){}
 ~Timer(){timing[i]+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();++counts[i];}
#else
 explicit Timer(int) {}
#endif
};
}
'''
 replace('namespace igo_local_planner {',support)
 replace('  Match best; best.distance=1e100;', '  experiment::Timer timer(1);\n  Match best; best.distance=1e100;')
 replace('  // Bound displacement of every footprint point,', '  experiment::Timer timer(2);\n  // Bound displacement of every footprint point,')
 replace('  State n=s;', '  experiment::Timer timer(0);\n  State n=s;')
 replace('  Evaluation out;State s=start;double score=0,t=0,radius=0;', '  Evaluation out;State s=start;double score=0,t=0,radius=0;size_t step=0;')
 replace('    State next=Optimizer::advance(s,sampled(u,t,p),dt,p); double obstacle=0;', '''    State next;
    if(experiment::prediction) {
      const auto* q=experiment::prediction+step*6;
      next={q[0],q[1],q[2],q[3],q[4]};
    } else next=Optimizer::advance(s,sampled(u,t,p),dt,p);
    double obstacle=0;''')
 old='''    const auto match=nearest(next,ref,arc,index);index=match.index;last_progress=match.arc;
    double heading=angle(next.yaw-match.yaw);
    if(p.overwrite_orientation && next.v<0) heading=angle(heading+M_PI);
    score+=dt*(p.path_weight*sq(match.distance)+p.heading_weight*sq(heading)+
               p.obstacle_weight*sq(obstacle/252.)+.04*sq(next.omega)+.02*sq(next.v-s.v));'''
 replace(old,'''    if(experiment::prediction) score+=experiment::prediction[step*6+5]+dt*p.obstacle_weight*sq(obstacle/252.);
    else {
'''+old+'''\n    }
    ++step;''')
 replace('  score-=p.progress_weight*last_progress;\n  if(terminal) {','  if(!experiment::prediction) score-=p.progress_weight*last_progress;\n  if(terminal && !experiment::prediction) {')
 replace('''        scores[i]=consider(population[i]);order[i]=i;
      }''','''        order[i]=i;
      }
      std::vector<double> predictions;
      if(experiment::callback) {
        experiment::Timer timer(3);
        std::vector<double> controls;for(const auto& u:population) controls.insert(controls.end(),u.begin(),u.end());
        std::vector<double> states;for(auto s:ref) {states.push_back(s.x);states.push_back(s.y);states.push_back(s.yaw);}
        double initial_state[]={start.x,start.y,start.yaw,start.v,start.omega};
        double params[]={p.radius,p.forward,p.reverse,p.angular,p.acceleration,p.angular_acceleration,p.period,p.horizon,
          double(p.knots),double(p.direction),double(p.allow_reverse),double(p.overwrite_orientation),p.path_weight,
          p.heading_weight,p.progress_weight,p.xy_tolerance,double(p.goal_yaw_required)};
        const int steps=1+int(std::ceil((p.horizon-p.period-1e-9)/.2));predictions.resize(p.samples*steps*6);
        if(experiment::callback(controls.data(),p.samples,initial_state,states.data(),int(ref.size()),params,terminal,predictions.data()))
          throw std::runtime_error("experimental batch callback failed");
      }
      const size_t stride=predictions.empty()?0:predictions.size()/p.samples;
      for(int i=0;i<p.samples;++i) {
        experiment::prediction=predictions.empty()?nullptr:predictions.data()+i*stride;
        scores[i]=consider(population[i]);
      }
      experiment::prediction=nullptr;''')
 # Record/recheck chosen command against the original double-precision rollout.
 replace('  result.valid=best.valid;','''  if(experiment::callback && best.valid) {
    experiment::Timer timer(4);
    auto exact=evaluate(best_u,start,ref,arc,grid,polygon,p,terminal);
    if(!exact.valid) {best=Evaluation();} else best=exact;
  }
  result.valid=best.valid;''')
 s='#include <stdexcept>\n'+s
 (o/'core_experiment.cpp').write_text(s)
 bridge=(Path(__file__).with_name('bridge.cpp')).read_text();(o/'bridge.cpp').write_text(bridge)
 cmd=['g++','-std=c++14','-O3','-Wall','-Wextra','-Werror','-shared','-fPIC','-I'+str(ROOT/'src/navigation_arena/igo_local_planner/include'),str(o/'bridge.cpp'),'-o',str(o/'igo_bridge.so')]
 subprocess.run(cmd,check=True)
 profile_cmd=cmd[:-2]+['-DIGO_BATCH_PROFILE', '-o', str(o/'igo_profile.so')]
 subprocess.run(profile_cmd,check=True)
 (o/'core_original.cpp').write_text(original.replace('namespace igo_local_planner {',support,1))
 (o/'bridge_original.cpp').write_text(bridge.replace('core_experiment.cpp','core_original.cpp'))
 original_cmd=cmd.copy();original_cmd[-3]=str(o/'bridge_original.cpp');original_cmd[-1]=str(o/'igo_original.so')
 subprocess.run(original_cmd,check=True)
 (o/'bridge_manifest.json').write_text(json.dumps({'source_sha256':hashlib.sha256(original.encode()).hexdigest(),'generated_sha256':hashlib.sha256(s.encode()).hexdigest(),'command':cmd,'production_modified':False},indent=2)+'\n')
if __name__=='__main__':main()
