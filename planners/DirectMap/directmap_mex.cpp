// A0188. Liu et al., IEEE T-ITS (2017), Sections II.B-D, III.A.
// Direct control-to-trajectory tables with collision-pruned lookup trees.
#include "arc_geometry.hpp"
#include <cstdint>
#include <unordered_map>
#include <queue>
namespace {
struct Arc{double len,k;};
using Path=std::vector<Arc>;
mxArray* commands(const Path& path) {
 mxArray* a=mxCreateDoubleMatrix(path.size(),2,mxREAL);
 double* out=mxGetPr(a);
 for(size_t j=0;j<path.size();++j){out[j]=path[j].len;out[j+path.size()]=path[j].k;}
 return a;
}
Pose advance(Pose q,Arc a){
 const double s=a.len,h=q[2],t=h+s*a.k;
 if(std::abs(a.k)<1.e-10){q[0]+=s*std::cos(h);q[1]+=s*std::sin(h);}
 else {q[0]+=(std::sin(t)-std::sin(h))/a.k;q[1]+=(std::cos(h)-std::cos(t))/a.k;}
 q[2]=wrap(t);return q;
}
double sq(double x){return x*x;}
void need(bool q){if(!q)mexErrMsgIdAndTxt("Direct:Arguments","Incorrect solver input");}
struct Node{Pose q;int prev;Arc edge;double cost;};
using Tree=std::vector<Node>;
// h of Eqs. (8)-(9): integrate max(k|x|,|y|) over the parked rectangle.
// Clip each supporting linear function to the sector where it dominates.
Poly clip(const Poly& x,P n){
 Poly z;if(x.empty())return z;
 P a=x.back();double u=dot(a,n);
 for(P b:x){
  double v=dot(b,n);if((u<0)!=(v<0))z.push_back(a+(b-a)*(u/(u-v)));
  if(v>=0)z.push_back(b);
  u=v;a=b;
 }return z;
}
double H(Pose q,Pose goal,double front,double rear,double half){
 P z=P{goal[0],goal[1]}+rotate(P{(front-rear)/2,0},goal[2]);
 Poly L=body(q,front,rear,half);for(P& p:L)p=rotate(p-z,-goal[2]);
 const double ratio=(front+rear)/(2*half);
 P normals[]={{1,0},{-1,0},{0,ratio},{0,-ratio}};
 double sum=0;
 for(P n:normals){
  Poly l=L;for(P r:normals)l=clip(l,n-r);
  for(size_t j=2;j<l.size();++j)sum+=std::abs(cross(l[j-1]-l[0],l[j]-l[0]))*dot(l[0]+l[j-1]+l[j],n)/6;
 }return sum;
}
struct Match{
 double dist;int i,j;
 bool operator<(const Match& b)const{return dist<b.dist;}
};
using Key=std::int64_t;
struct Bin {
 double resolution;int na;
 Key code(int i,int j,int h)const{return (Key(i+100000)*200001+j+100000)*na+(h+na)%na;}
 int xy(double p)const{return int(std::floor(p/resolution));}
 int angle(double t)const{return int(std::floor((t+pi)*na/tau))%na;}
};
}
#ifdef _WIN32
#define D_EXPORT __declspec(dllexport)
#else
#define D_EXPORT
#endif
extern "C" D_EXPORT void mexFunction(int nlhs,mxArray *plhs[],int nrhs,const mxArray *prhs[]){
 need((nrhs==4||nrhs==5)&&nlhs==2&&mxIsDouble(prhs[0])&&mxIsDouble(prhs[1])&&mxIsCell(prhs[2])&&mxIsDouble(prhs[3]));
 need(mxGetNumberOfElements(prhs[0])==3&&mxGetNumberOfElements(prhs[1])==3&&mxGetNumberOfElements(prhs[3])==14);
 const double *s=mxGetPr(prhs[0]),*e=mxGetPr(prhs[1]),*p=mxGetPr(prhs[3]);
 Pose root={s[0],s[1],s[2]},target={e[0],e[1],e[2]};
 Geometry g;g.front=p[0];g.rear=p[1];g.half=p[2];
 g.bounds={-1e4,-1e4,1e4,1e4};
 for(size_t j=0;j<mxGetNumberOfElements(prhs[2]);++j){
  const mxArray *v=mxGetCell(prhs[2],j);need(mxIsDouble(v)&&mxGetN(v)==2&&mxGetM(v)>2);
  const double *x=mxGetPr(v);size_t n=mxGetM(v);Poly poly;Box box;
  for(size_t i=0;i<n;++i){P pt{x[i],x[n+i]};poly.push_back(pt);box.add(pt);}g.obstacles.push_back(poly);g.boxes.push_back(box);
 }
 double L=p[3],phi=p[4],ds=p[5],cap=p[12];int ka=int(p[6]),kb=int(p[7]),nf=int(p[8]),nb=int(p[9]),nt=int(p[10]),keep=int(p[11]);double tol=p[13];
 need(phi>0&&ka>0&&kb>ka&&kb%ka==0&&nf>0&&nb>0&&nt>0&&keep>0&&tol>0);
 const double ideal=H(target,target,g.front,g.rear,g.half);
 auto cost=[&](Arc a){return std::abs(a.len)*(1+sq(std::atan(L*a.k))+std::abs(a.k));};
 auto began=std::chrono::steady_clock::now();auto secs=[&](){return std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count();};
 Tree F={{root,-1,{0,0},0}},B={{target,-1,{0,0},0}};
 std::vector<double> S1,S2;
 for(int m=-ka;m<=ka;++m)S1.push_back(std::tan(phi*m/ka)/L);
 for(int m=-kb;m<=kb;++m)S2.push_back(std::tan(phi*m/kb)/L);
 bool timeout=false;
 // All prefixes, all sampled directions. An obstacle invalidates the entire suffix.
 auto grow=[&](Tree& T,int depth,int stops){
  int lo=0;for(int d=0;d<depth;++d){int hi=(int)T.size();
   for(int i=lo;i<hi;++i){
    if(i%512==0&&secs()>cap){timeout=true;return;}
    Node parent=T[i];int n=d?1:stops;
    for(int w=1;w<=n;++w)for(int gear:{1,-1})for(double k:S1){
     Arc edge={ds*gear*w/n,k};
     if(i&&edge.k==parent.edge.k&&edge.len==-parent.edge.len)continue; // return to grandparent
     if(!g.free(parent.q,edge.len,edge.k))continue;
     T.push_back({advance(parent.q,edge),i,edge,parent.cost+cost(edge)});
    }
   }lo=hi;
  }
 };
 grow(B,nb,nt);if(!timeout)grow(F,nf,1);
 double tableTime=secs();Bin grid{tol,72};std::unordered_map<Key,std::vector<int>> bins;
 for(int j=1;j<int(B.size());++j){
  Pose b=B[j].q;bins[grid.code(grid.xy(b[0]),grid.xy(b[1]),grid.angle(b[2]))].push_back(j);
 }
 std::priority_queue<Match> pool;
 double nLook=0,nClose=0;
 for(int i=0;i<int(F.size())&&!timeout;++i){
  if(i%512==0&&secs()>cap){timeout=true;break;}
  Pose f=F[i].q;int x=grid.xy(f[0]),y=grid.xy(f[1]),a=grid.angle(f[2]);
  for(int dx=-1;dx<=1;++dx)for(int dy=-1;dy<=1;++dy)for(int da=-1;da<=1;++da){
   auto t=bins.find(grid.code(x+dx,y+dy,a+da));if(t==bins.end())continue;
   for(int j:t->second){
    ++nLook;Pose b=B[j].q;double yaw=f[2]-b[2];if(std::abs(yaw)>pi)yaw+=yaw>0?-tau:tau;
    if(std::abs(yaw)>tau/grid.na||sq(f[0]-b[0])+sq(f[1]-b[1])>sq(tol))continue;
    P goal=P{f[0],f[1]}+rotate(P{target[0]-b[0],target[1]-b[1]},yaw);
    double dist=sq(goal.x-target[0])+sq(goal.y-target[1])+sq(L*yaw);
    if(dist>sq(1.5*tol))continue;
    ++nClose;
    if(pool.size()<size_t(keep)||dist<pool.top().dist){
     if(pool.size()==size_t(keep))pool.pop();
     pool.push({dist,i,j});
    }
   }
  }
 }
 double meetTime=secs(),best=1.e30,tests=0,exact=0;Path solution;
 // The last three commands use the fine steering alphabet, with the same
 // movement directions and time intervals. Never splice mismatched poses.
 while(!pool.empty()&&!timeout){
  Match m=pool.top();pool.pop();if(secs()>cap){timeout=true;break;}
  Path chain;
  for(int i=m.i;i>0;i=F[i].prev)chain.push_back(F[i].edge);
  std::reverse(chain.begin(),chain.end());
  for(int j=m.j;j>0;j=B[j].prev)chain.push_back({-B[j].edge.len,B[j].edge.k});
  int n=int(chain.size()),cut=std::max(0,n-3);
  Pose q=root;double base=0;bool ok=true;
  for(int t=0;t<cut;++t){Arc a=chain[t];if(!g.free(q,a.len,a.k)){ok=false;break;}q=advance(q,a);base+=cost(a);}
  if(!ok||base>=best)continue;
  auto refine=[&](auto&& rec,Pose start,int pos,double value)->void{
   if(pos==n){
    ++tests;
    if(std::abs(start[0]-e[0])>.0498||std::abs(start[1]-e[1])>.0498||std::abs(wrap(start[2]-e[2]))>.0174)return;
    ++exact;double J=value+sq(H(start,target,g.front,g.rear,g.half)-ideal);if(J>=best)return;
    Pose z=q;for(int k=cut;k<n;++k){Arc b=chain[k];if(!g.free(z,b.len,b.k))return;z=advance(z,b);}
    best=J;solution=chain;
    if(nrhs==5 && secs()<=cap){
     // Materialize the verified command chain on the live MATLAB clock.
     mxArray* args[]={const_cast<mxArray*>(prhs[4]),commands(chain),mxCreateDoubleScalar(J)};
     int status=mexCallMATLAB(0,nullptr,3,args,"feval");
     mxDestroyArray(args[1]);mxDestroyArray(args[2]);
     need(status==0);
    }
    return;
   }
   for(double k:S2){
    chain[pos].k=k;double v=value+cost(chain[pos]);if(v>=best)continue;
    rec(rec,advance(start,chain[pos]),pos+1,v);
   }
  };
  refine(refine,q,cut,base);
 }
 if(timeout)solution.clear();
 plhs[0]=commands(solution);
 double stats[]={double(F.size()),double(B.size()),tableTime,meetTime,nLook,nClose,tests,exact,best,secs(),double(timeout)};
 plhs[1]=mxCreateDoubleMatrix(1,11,mxREAL);std::copy(stats,stats+11,mxGetPr(plhs[1]));
}
