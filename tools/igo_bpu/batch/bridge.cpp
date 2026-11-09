// Isolated no-ROS ABI around the production optimizer and exact collision checks.
#include "core_experiment.cpp"
using namespace igo_local_planner;
extern "C" {
int igo_solve(const double* robot,const double* reference,int n,const unsigned char* cells,
 int width,int height,const double* geometry,const double* config,int terminal,unsigned seed,
 experiment::Callback callback,double* output,double* trajectory,double* timing,unsigned* counts) {
 try {
  experiment::callback=callback;experiment::prediction=nullptr;
  std::fill(experiment::timing,experiment::timing+8,0.);std::fill(experiment::counts,experiment::counts+8,0);
  Grid g;g.width=width;g.height=height;g.resolution=geometry[0];g.origin_x=geometry[1];g.origin_y=geometry[2];
  g.cells.assign(cells,cells+width*height);g.prepare();
  std::vector<State> ref;for(int i=0;i<n;++i) ref.push_back({reference[3*i],reference[3*i+1],reference[3*i+2],0,0});
  State s{robot[0],robot[1],robot[2],robot[3],robot[4]};Parameters p;
  p.direction=int(config[0]);p.overwrite_orientation=bool(config[1]);p.samples=int(config[2]);
  std::vector<Point> footprint{{1.32,.5},{1.32,-.5},{-.62,-.5},{-.62,.5}};
  Optimizer optimizer(seed);auto r=optimizer.solve(s,ref,g,footprint,p,terminal);
  output[0]=r.valid;output[1]=r.command.v;output[2]=r.omega;output[3]=r.cost;output[4]=r.elapsed_ms;
  output[5]=r.evaluations;output[6]=r.trajectory.size();
  for(size_t i=0;i<r.trajectory.size();++i) {auto q=r.trajectory[i];double a[]={q.x,q.y,q.yaw,q.v,q.omega};std::copy(a,a+5,trajectory+5*i);}
  std::copy(experiment::timing,experiment::timing+8,timing);std::copy(experiment::counts,experiment::counts+8,counts);
  experiment::callback=nullptr;return 0;
 } catch(...) {experiment::callback=nullptr;experiment::prediction=nullptr;return -1;}
}
// Oracle for batch output accuracy, distinct from optimization ranking.
static void rollout_reference(const double* u,int n,const double* robot,const double* reference,int nr,
 const double* config,int terminal,double* output,bool canonical_zero) {
 Parameters p;p.radius=config[0];p.forward=config[1];p.reverse=config[2];p.angular=config[3];
 p.acceleration=config[4];p.angular_acceleration=config[5];p.period=config[6];p.horizon=config[7];p.knots=int(config[8]);
 p.direction=int(config[9]);p.allow_reverse=config[10];p.overwrite_orientation=config[11];
 p.path_weight=config[12];p.heading_weight=config[13];p.progress_weight=config[14];p.xy_tolerance=config[15];p.goal_yaw_required=config[16];
 std::vector<State> ref;for(int j=0;j<nr;++j) ref.push_back({reference[3*j],reference[3*j+1],reference[3*j+2],0,0});
 std::vector<double> arc(nr,0);for(int j=1;j<nr;++j) arc[j]=arc[j-1]+std::hypot(ref[j].x-ref[j-1].x,ref[j].y-ref[j-1].y);
 int steps=1+int(std::ceil((p.horizon-p.period-1e-9)/.2));
 for(int i=0;i<n;++i) {
  State s{robot[0],robot[1],robot[2],robot[3],robot[4]};std::vector<double> controls(u+i*2*p.knots,u+(i+1)*2*p.knots);
  double t=0,progress=0;size_t index=0;int k=0;
  while(t<p.horizon-1e-9) {
   // Optional diagnostic oracle only: use the same representation-level zero
   // convention as the graph. The solver and default oracle stay unchanged.
   if(canonical_zero && k) {
    if(std::abs(s.v)<1e-7) s.v=0;
    if(std::abs(s.omega)<1e-7) s.omega=0;
   }
   double dt=std::min(t==0?p.period:.2,p.horizon-t);State next=Optimizer::advance(s,sampled(controls,t,p),dt,p);
   auto m=nearest(next,ref,arc,index);index=m.index;progress=m.arc;double heading=angle(next.yaw-m.yaw);
   if(p.overwrite_orientation&&next.v<0) heading=angle(heading+M_PI);
   double score=dt*(p.path_weight*sq(m.distance)+p.heading_weight*sq(heading)+.04*sq(next.omega)+.02*sq(next.v-s.v));
   s=next;t+=dt;
   if(k==steps-1) {
    score-=p.progress_weight*progress;
    if(terminal) {double d=std::hypot(s.x-ref.back().x,s.y-ref.back().y);score+=7*sq(d)+(p.goal_yaw_required?3*sq(angle(s.yaw-ref.back().yaw)):0);
     if(d<p.xy_tolerance) score+=2*sq(s.v);}
   }
   double q[]={s.x,s.y,s.yaw,s.v,s.omega,score};std::copy(q,q+6,output+(i*steps+k)*6);++k;
  }
 }
}
void igo_rollout_reference(const double* u,int n,const double* robot,const double* reference,int nr,
 const double* config,int terminal,double* output) {
 rollout_reference(u,n,robot,reference,nr,config,terminal,output,false);
}
void igo_rollout_reference_canonical(const double* u,int n,const double* robot,const double* reference,int nr,
 const double* config,int terminal,double* output) {
 rollout_reference(u,n,robot,reference,nr,config,terminal,output,true);
}
}
