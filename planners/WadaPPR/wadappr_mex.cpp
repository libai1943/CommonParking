// Wada, Yoon & Hashimoto (2003), section III, figs 5-8.
// The terminal parking possibility region is parametrized by the angle,
// turning radius and signed travel along the centre line of the bay.
#include "arc_geometry.hpp"
namespace {
struct Arc { double ds,k; };
using Path=std::vector<Arc>;
Pose go(Pose q,Arc a){
 double h=q[2],t=h+a.ds*a.k;
 if(a.k==0){q[0]+=a.ds*cos(h);q[1]+=a.ds*sin(h);}
 else {q[0]+=(sin(t)-sin(h))/a.k;q[1]+=(cos(h)-cos(t))/a.k;}
 q[2]=wrap(t);return q;
}
struct Node {Pose q;Path prefix;double near;};
struct Entry{Path path;Pose point;double radius,length;int angle,changes;};
void chk(bool ok){if(!ok)mexErrMsgIdAndTxt("PPR:args","Check PPR geometry input.");}
}
#ifdef _WIN32
#define PPR_EXPORT __declspec(dllexport)
#else
#define PPR_EXPORT
#endif
extern "C" PPR_EXPORT void mexFunction(int nlhs,mxArray *plhs[],int nrhs,const mxArray *prhs[]){
 chk(nrhs==4&&nlhs==2&&mxIsDouble(prhs[0])&&mxIsDouble(prhs[1])&&mxIsCell(prhs[2])&&mxIsDouble(prhs[3]));
 chk(mxGetNumberOfElements(prhs[0])==3&&mxGetNumberOfElements(prhs[1])==3&&mxGetNumberOfElements(prhs[3])==11);
 const double *s=mxGetPr(prhs[0]),*e=mxGetPr(prhs[1]),*p=mxGetPr(prhs[3]);
 Pose root={s[0],s[1],s[2]},target={e[0],e[1],e[2]};
 Geometry g;g.front=p[0];g.rear=p[1];g.half=p[2];g.bounds={-1e4,-1e4,1e4,1e4};
 for(size_t j=0;j<mxGetNumberOfElements(prhs[2]);++j){
  const mxArray *v=mxGetCell(prhs[2],j);chk(mxIsDouble(v)&&mxGetN(v)==2&&mxGetM(v)>2);
  const double *x=mxGetPr(v);size_t n=mxGetM(v);Poly poly;Box box;
  for(size_t i=0;i<n;++i){P pt{x[i],x[n+i]};poly.push_back(pt);box.add(pt);}g.obstacles.push_back(poly);g.boxes.push_back(box);
 }
 const double rmin=1./p[3], step=p[4],cap=p[5],shift=p[6],nrad=p[7],keep=p[8],depth=p[9];bool lane=p[10]>.5;
 chk(rmin>0&&nrad>=1&&step>0&&keep>=1&&cap>0);
 auto t0=std::chrono::steady_clock::now();auto sec=[&](){return std::chrono::duration<double>(std::chrono::steady_clock::now()-t0).count();};
 auto local=[&](Pose v){return rotate(P{v[0]-e[0],v[1]-e[1]},-e[2]);};
 std::vector<Node> queue={{root,{},0}};bool timeout=false;double tries=0,passed=0,stages=0,chosen=0,visited=0;
 std::vector<Entry> ok;Entry best={};
 for(int h=0;h<=depth&&!timeout;++h){
  stages=h;std::vector<Node> next;
  for(const Node &z:queue){
   if(sec()>cap){timeout=true;break;}
   Pose a=z.q;P b=local(a);++visited;double yaw=wrap(a[2]-e[2]);double sy=sin(yaw),cy=cos(yaw);
   int prev=h==0?0:(z.prefix.back().ds>0?1:-1);
   // PPR centres reachable by line + circular arc (row) or by
   // the two circular commands (lane). Solve the centre-line equality
   // analytically in the goal frame; never snap a pose to a waypoint.
   for(int absdeg=1;absdeg<=89;++absdeg)for(int side:{-1,1}){
    double alpha=side*absdeg*pi/180.,u=wrap(alpha-yaw),v=-alpha;
    if(fabs(u)<1e-8||fabs(u)>pi*.76)continue;
    double ca=cos(alpha),sa=sin(alpha);
    for(int dir:{-1,1})for(int d:{-1,1}){
     if(prev&&prev==d)continue;
     double w1=std::copysign(1.,u)*d,w2=std::copysign(1.,v)*dir;
     double x1=w1*(sa-sy),y1=w1*(cy-ca),x2=-w2*sa,y2=w2*(ca-1);
     if(lane&&fabs(y1)<1e-9)continue;
     bool solveRad=lane||fabs(sy)<1.e-6;
     for(int j=0;j<nrad;++j){
      double R2=rmin*(1.+j*step);
      for(int i=0;i<(solveRad?1:nrad);++i){
       double R1=rmin*(1.+i*step),L=0;
       if(solveRad){if(fabs(y1)<1.e-9)continue;R1=-(b.y+y2*R2)/y1;}
       else L=-(b.y+y1*R1+y2*R2)/sy;
       if(R1<rmin-1e-10||R1>35||L*d< -1e-8||fabs(L)>12)continue;
       double F=-(b.x+L*cy+x1*R1+x2*R2);
       if(fabs(F)>(lane?2.45:5.7)||fabs(u)*R1>12||fabs(v)*R2>10)continue;
       ++tries;Path tail;if(fabs(L)>1.e-7)tail.push_back({L,0});
       tail.push_back({d*fabs(u)*R1,w1/R1});Arc entry={dir*fabs(v)*R2,w2/R2};
       Pose point=a;for(auto piece:tail)point=go(point,piece);
       Pose straight=go(point,entry);
       if(!g.free(straight,F,0)||!g.free(point,entry.ds,entry.k))continue;
       Pose q=a;bool free=true;
       for(auto piece:tail){if(!g.free(q,piece.ds,piece.k)){free=false;break;}q=go(q,piece);}
       if(!free)continue;
       tail.push_back(entry);if(fabs(F)>1.e-7)tail.push_back({F,0});
       Path path=z.prefix;path.insert(path.end(),tail.begin(),tail.end());
       double len=0;int last=0,changes=0;for(auto arc:path){len+=fabs(arc.ds);if(last*arc.ds<0)++changes;last=arc.ds>0?1:-1;}
       ok.push_back({path,point,R2,len,side*absdeg,changes});++passed;
      }
     }
    }
   }
   if(!ok.empty()||h==depth)continue;
   // Extra switchback after an unsuccessful PPR approach. Place the next
   // stop near the bay and centreline. Sample one distance/steering command.
   for(int d:{-1,1}){
    if(prev&&prev==d)continue;
    for(double gain:{0.,-1.,1.,-.7,.7,-.4,.4})for(int k=1;k<=int(6.5/shift);++k){
     Arc arc={d*k*shift,gain/rmin};if(!g.free(a,arc.ds,arc.k))break;
     Pose q=go(a,arc);P f=local(q);double dist=std::hypot(f.x,f.y);
     Path path=z.prefix;path.push_back(arc);next.push_back({q,path,dist});
    }
   }
  }
  if(!ok.empty()&&!timeout){
   // The feasible region is represented by sampled (position,angle)
   // pairs. Prefer few reversals; Fig.6 smallest angle, Fig.7 near mean.
   int few=100;for(auto&a:ok)few=std::min(few,a.changes);
   double mean=0;int n=0;bool seen[90]={};
   for(auto&a:ok)if(a.changes==few&&!seen[abs(a.angle)]){seen[abs(a.angle)]=true;mean+=abs(a.angle);++n;}
   mean=lane?mean/n:0.;double err=1.e6;
   for(auto&a:ok)if(a.changes==few)err=std::min(err,std::abs(abs(a.angle)-mean));
   double length=1.e6;for(auto&a:ok)if(a.changes==few&&fabs(abs(a.angle)-mean)<=err+1.e-8&&a.length<length){best=a;length=a.length;}
   chosen=mean;break;
  }
  std::stable_sort(next.begin(),next.end(),[](const Node&a,const Node&b){return a.near<b.near;});
  if(next.size()>size_t(keep))next.resize(size_t(keep));queue.swap(next);
 }
 plhs[0]=mxCreateDoubleMatrix(best.path.size(),2,mxREAL);double* out=mxGetPr(plhs[0]);
 for(size_t j=0;j<best.path.size();++j){out[j]=best.path[j].ds;out[j+best.path.size()]=best.path[j].k;}
 std::vector<double> stats={tries,passed,stages,visited,double(best.angle),best.radius,chosen,double(best.changes),best.length,sec(),double(timeout),best.point[0],best.point[1],best.point[2]};
 plhs[1]=mxCreateDoubleMatrix(1,stats.size(),mxREAL);std::copy(stats.begin(),stats.end(),mxGetPr(plhs[1]));
}
