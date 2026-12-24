// A0174, Li et al. (2023), Algorithm 1. Reverse uniform-cost search with
// two one-gear Dubins shots. Only swept polygon geometry is shared.
#include "arc_geometry.hpp"
#include <queue>
#include <cstdint>
#include <unordered_map>
#include <utility>
namespace {
struct Arc{double len,k;};
using Path=std::vector<Arc>;
Pose advance(Pose q,Arc a){
 const double s=a.len,h=q[2],t=h+s*a.k;
 if(std::abs(a.k)<1.e-10){q[0]+=s*std::cos(h);q[1]+=s*std::sin(h);}
 else {q[0]+=(std::sin(t)-std::sin(h))/a.k;q[1]+=(std::cos(h)-std::cos(t))/a.k;}
 q[2]=wrap(t);return q;
}
Path dubins(Pose q,Pose z,int gear,double k){
 // Normalize so travel is forward. Reversing adds pi to both headings
 // and changes the curvature sign, preserving the world footprint.
 const double dx=z[0]-q[0],dy=z[1]-q[1],a0=std::atan2(dy,dx);
 const double d=std::hypot(dx,dy)*k,off=(gear<0?pi:0)-a0;
 double best=1.e30;Path ans;
 for(int sign:{1,-1}){
  const double a=positive(sign*(q[2]+off)),b=positive(sign*(z[2]+off));
  const double sa=std::sin(a),sb=std::sin(b),ca=std::cos(a),cb=std::cos(b),cab=std::cos(a-b);
  auto add=[&](double f,double m,double l,int j,int h){
   f=positive(f);l=positive(l);
   if(f+m+l>=best)return;
   Path v={{gear*f/k,gear*sign*k},{gear*m/k,gear*sign*j*k},{gear*l/k,gear*sign*h*k}};
   Pose out=q;for(auto u:v)out=advance(out,u);
   if(std::hypot(out[0]-z[0],out[1]-z[1])>1.e-6||std::abs(wrap(out[2]-z[2]))>1.e-7)return;
   best=f+m+l;ans=v;
  };
  double r=d*d+2-2*cab+2*d*(sa-sb);
  if(r>=-1.e-11){double t=std::atan2(cb-ca,d+sa-sb);add(t-a,std::sqrt(std::max(0.,r)),b-t,0,1);}
  r=d*d-2+2*cab+2*d*(sa+sb);
  if(r>=-1.e-11){double m=std::sqrt(std::max(0.,r)),t=std::atan2(-ca-cb,d+sa+sb)+std::atan2(2.,m);add(t-a,m,t-b,0,-1);}
  r=(6.-d*d+2*cab+2*d*(sb-sa))/8.;
  if(std::abs(r)<=1.){double m=tau-std::acos(r);double t=positive(-a-std::atan2(ca-cb,d+sa-sb)+m/2);add(t,m,b-a-t+m,-1,1);}
 }
 return ans;
}
struct Node {Pose q;double cost,run;int prev,gear,turn,switches;Arc edge;uint64_t key;};
struct Entry{double c;int j;bool operator<(const Entry&o)const{return c!=o.c?c>o.c:j>o.j;}};
void need(bool q){if(!q)mexErrMsgIdAndTxt("CommonParking:GHAMine","Invalid GHA inputs.");}
}
#ifdef _WIN32
#define GH_EXPORT __declspec(dllexport)
#else
#define GH_EXPORT
#endif
extern "C" GH_EXPORT void mexFunction(int nlhs,mxArray *plhs[],int nrhs,const mxArray *prhs[]){
 need(nrhs==4&&nlhs==2&&mxIsDouble(prhs[0])&&mxIsDouble(prhs[1])&&mxIsCell(prhs[2])&&mxIsDouble(prhs[3]));
 need(mxGetNumberOfElements(prhs[0])==3&&mxGetNumberOfElements(prhs[1])==3&&mxGetNumberOfElements(prhs[3])==20);
 const double *s=mxGetPr(prhs[0]),*e=mxGetPr(prhs[1]),*p=mxGetPr(prhs[3]);
 Pose root={e[0],e[1],e[2]},target={s[0],s[1],s[2]};
 Geometry g;g.front=p[0];g.rear=p[1];g.half=p[2];
 g.bounds={std::min(e[0],s[0])-p[18],std::min(e[1],s[1])-p[18],std::max(e[0],s[0])+p[18],std::max(e[1],s[1])+p[18]};
 for(size_t j=0;j<mxGetNumberOfElements(prhs[2]);++j){
  const mxArray *v=mxGetCell(prhs[2],j);need(mxIsDouble(v)&&mxGetN(v)==2&&mxGetM(v)>2);
  const double *x=mxGetPr(v);size_t n=mxGetM(v);Poly poly;Box box;
  for(size_t i=0;i<n;++i){P pt{x[i],x[n+i]};poly.push_back(pt);box.add(pt);}g.obstacles.push_back(poly);g.boxes.push_back(box);
 }
 const double step=p[5],bin=p[6],cusp=p[9],longback=p[10],sw=p[11],steer=p[12];
 const int ntheta=int(p[7]),nfp=int(p[8]),nstep=int(p[15]),stride=int(p[16]),limit=int(p[17]);
 need(step>0&&bin>0&&ntheta>1&&nfp>0&&nstep>0&&stride>0);
 const uint64_t nx=uint64_t(2.+(g.bounds[2]-g.bounds[0])/bin);
 const uint64_t ny=uint64_t(2.+(g.bounds[3]-g.bounds[1])/bin);
 auto key=[&](Pose q,int gear){
  auto i=uint64_t((q[0]-g.bounds[0])/bin),j=uint64_t((q[1]-g.bounds[1])/bin);
  auto h=uint64_t(std::lround(positive(q[2])*ntheta/tau))%ntheta;
  return i+nx*(j+ny*(h+ntheta*(gear<0)));
 };
 auto in=[&](Pose q){return q[0]>=g.bounds[0]&&q[1]>=g.bounds[1]&&q[0]<g.bounds[2]&&q[1]<g.bounds[3];};
 std::priority_queue<Entry> pq; std::unordered_map<uint64_t,int> best;
 std::vector<Node> pool;pool.reserve(100000);std::vector<Path> paths;
 pool.push_back({root,0,0,-1,0,0,0,{0,0},key(root,1)});pq.push({0,0});best[pool[0].key]=0;
 int iter=0,shots=0;double first=-1;
 auto then=std::chrono::steady_clock::now();auto secs=[&](){return std::chrono::duration<double>(std::chrono::steady_clock::now()-then).count();};
 while(!pq.empty() && iter<limit && int(paths.size())<nfp){
  if(iter%32==0&&secs()>p[14])break;
  int i=pq.top().j;pq.pop();const Node v=pool[i];if(best[v.key]!=i)continue;
  best[v.key]=-1;++iter;
  // Search directions are time-reversed, so positive length is actual backing.
  if(iter%stride==0)for(int gear:{1,-1}){
   ++shots;Path shot=dubins(v.q,target,gear,gear>0?p[4]:p[3]);if(shot.empty())continue;
   Pose q=v.q;bool ok=true;
   for(auto a:shot)if(std::abs(a.len)>1.e-10){
    if(!g.free(q,a.len,a.k)){ok=false;break;}q=advance(q,a);
   }
   if(!ok)continue;
   Path out;auto append=[&](Arc a){if(std::abs(a.len)<1.e-9)return;
    a.len=-a.len;
    if(!out.empty()&&std::abs(out.back().k-a.k)<1.e-10&&out.back().len*a.len>0)out.back().len+=a.len;
    else out.push_back(a);
   };
   for(auto j=shot.rbegin();j!=shot.rend();++j)append(*j);
   for(int j=i;j>0;j=pool[j].prev)append(pool[j].edge);
   if(first<0)first=secs();paths.push_back(std::move(out));
  }
  for(int gear:{1,-1})for(int turn=-nstep;turn<=nstep;++turn){
   Arc a{step*gear,(gear>0?p[4]:p[3])*turn/nstep};Pose next=advance(v.q,a);
   if(!in(next))continue;
   uint64_t code=key(next,gear);auto found=best.find(code);if(found!=best.end()&&found->second<0)continue;
   bool change=v.gear&&v.gear!=gear;double run=(change?0:v.run)+step;
   double d=step+(change?sw:0)+(steer*std::abs(turn-v.turn)/nstep);
   if(change&&v.switches>0&&v.run<cusp)d+=p[13]*(cusp-v.run)*(cusp-v.run);
   auto pen=[&](double x){return std::pow(std::max(0.,x-longback),2);};
   if(gear>0)d+=p[19]*(pen(run)-pen(run-step));
   double cost=v.cost+d;
   if(found!=best.end()&&pool[found->second].cost<=cost+1.e-10)continue;
   if(!g.free(v.q,a.len,a.k))continue;
   int j=int(pool.size());best[code]=j;pool.push_back({next,cost,run,i,gear,turn,v.switches+change,a,code});pq.push({cost,j});
  }
 }
 plhs[0]=mxCreateCellMatrix(paths.size(),1);
 for(size_t i=0;i<paths.size();++i){
  auto& v=paths[i];mxArray* a=mxCreateDoubleMatrix(v.size(),2,mxREAL);double* b=mxGetPr(a);
  for(size_t j=0;j<v.size();++j){b[j]=v[j].len;b[j+v.size()]=v[j].k;}
  mxSetCell(plhs[0],i,a);
 }
 double stats[]={double(iter),double(shots),double(paths.size()),first,secs(),double(pool.size())};
 plhs[1]=mxCreateDoubleMatrix(1,6,mxREAL);std::copy(stats,stats+6,mxGetPr(plhs[1]));
}
