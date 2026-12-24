// A0324 Yang et al., Sec. 3.1 & Table 1. Single-tree Sobol-RRT*.
#include "arc_geometry.hpp"
#include "steering_functions/reeds_shepp_state_space/reeds_shepp_state_space.hpp"
#include <cstdint>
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
struct Sobol3{
 uint32_t v[3][32]={},x[3]={};uint32_t count=0;
 Sobol3(){
  // Primitive polynomials x+1 and x^2+x+1. Initial digits 1 and (1,3).
  for(int j=0;j<32;++j)v[0][j]=uint32_t(1)<<(31-j);
  v[1][0]=v[2][0]=v[0][0];v[2][1]=uint32_t(3)<<30;
  for(int j=1;j<32;++j)v[1][j]=v[1][j-1]^(v[1][j-1]>>1);
  for(int j=2;j<32;++j)v[2][j]=v[2][j-2]^(v[2][j-2]>>2)^v[2][j-1];
 }
 Pose next(){uint32_t n=++count;int b=0;while(!(n&1)){n>>=1;++b;}Pose q;
  for(int d=0;d<3;++d){x[d]^=v[d][b];q[d]=double(x[d])/4294967296.;}return q;
 }
};
struct Node{Pose q;int parent,gear;double cost;Path path;std::vector<int> children;};
void need(bool q){if(!q)mexErrMsgIdAndTxt("CommonParking:SobolRS","Incorrect inputs");}
double charge(const Path& path,int gear,double flip){
 double cost=0.;
 for(auto a:path){int g=a.len>0?1:-1;cost+=std::abs(a.len)+(gear&&gear!=g?flip:0.);gear=g;}
 return cost;
}
int direction(const Path& path){return path.back().len>0?1:-1;}
double sq(double x){return x*x;}
}
#ifdef _WIN32
#define SOB_EXPORT __declspec(dllexport)
#else
#define SOB_EXPORT
#endif
extern "C" SOB_EXPORT void mexFunction(int nlhs,mxArray *plhs[],int nrhs,const mxArray *prhs[]){
 need(nrhs==4&&nlhs==2&&mxIsDouble(prhs[0])&&mxIsDouble(prhs[1])&&mxIsCell(prhs[2])&&mxIsDouble(prhs[3]));
 need(mxGetNumberOfElements(prhs[0])==3&&mxGetNumberOfElements(prhs[1])==3&&mxGetNumberOfElements(prhs[3])==11);
 const double *s=mxGetPr(prhs[0]),*e=mxGetPr(prhs[1]),*p=mxGetPr(prhs[3]);
 Pose root={s[0],s[1],s[2]},target={e[0],e[1],e[2]};
 Geometry g;g.front=p[0];g.rear=p[1];g.half=p[2];
 g.bounds={-1e4,-1e4,1e4,1e4};
 for(size_t j=0;j<mxGetNumberOfElements(prhs[2]);++j){
  const mxArray *v=mxGetCell(prhs[2],j);need(mxIsDouble(v)&&mxGetN(v)==2&&mxGetM(v)>2);
  const double *x=mxGetPr(v);size_t n=mxGetM(v);Poly poly;Box box;
  for(size_t i=0;i<n;++i){P pt{x[i],x[n+i]};poly.push_back(pt);box.add(pt);}g.obstacles.push_back(poly);g.boxes.push_back(box);
 }
 double k=p[3],step=p[4],r=p[5],flip=p[6],pad=p[7],yaw=p[8],cap=p[10];int K=int(p[9]);
 need(k>0&&step>0&&r>0&&K>0&&flip>=0&&pad>0);
 steering::Reeds_Shepp_State_Space rs(k);
 auto path=[&](Pose a,Pose b,double stop=1.e8){
  steering::State u{a[0],a[1],a[2],0,0},v{b[0],b[1],b[2],0,0};
  auto ctrls=rs.get_controls(u,v);Path B;B.reserve(ctrls.size());
  for(auto c:ctrls){double m=std::min(stop,std::abs(c.delta_s));
   if(m>1.e-9)B.push_back({std::copysign(m,c.delta_s),c.kappa});stop-=m;if(stop<1.e-9)break;}
  return B;
 };
 auto collisionFree=[&](Pose q,const Path& B){
  for(auto a:B){if(!g.free(q,a.len,a.k))return false;q=advance(q,a);}return true;
 };
 auto h=[&](Pose a,Pose b){return std::max(std::hypot(a[0]-b[0],a[1]-b[1]),std::abs(wrap(a[2]-b[2]))/k);};
 std::vector<Node> T;T.reserve(K+1);T.push_back({root,-1,0,0,{},{}});
 const double xmin=std::min(s[0],e[0])-pad,ymin=std::min(s[1],e[1])-pad;
 const double dx=std::abs(s[0]-e[0])+2*pad,dy=std::abs(s[1]-e[1])+2*pad;
 Sobol3 sample;int iter=0,rewires=0,parents=0,first=-1;double firstT=-1;
 std::vector<std::pair<int,Path>> goals;
 auto began=std::chrono::steady_clock::now();auto secs=[&](){return std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count();};
 for(int it=1;it<=K;++it){
  if(it%32==0&&secs()>cap)break;iter=it;
  Pose u=sample.next(),q={xmin+u[0]*dx,ymin+u[1]*dy,tau*u[2]-pi};
  double val=1e30;int nearest=0;
  for(int j=0;j<int(T.size());++j){Pose v=T[j].q;double a=std::abs(q[2]-v[2]);
   double z=sq(q[0]-v[0])+sq(q[1]-v[1])+sq(yaw*std::min(a,tau-a));
   if(z<val){val=z;nearest=j;}
  }
  Pose w=T[nearest].q;Path b=path(w,q,step);
  if(b.empty()||!collisionFree(w,b))continue;
  for(auto a:b)w=advance(w,a);
  std::vector<int> near;
  for(int j=0;j<int(T.size());++j)if(sq(w[0]-T[j].q[0])+sq(w[1]-T[j].q[1])<=r*r)near.push_back(j);
  int parent=nearest;double cost=T[parent].cost+charge(b,T[parent].gear,flip);
  for(int j:near)if(j!=nearest && T[j].cost+h(T[j].q,w)<cost-1e-10){
   auto l=path(T[j].q,w);if(l.empty())continue;
   double d=T[j].cost+charge(l,T[j].gear,flip);
   if(d<cost-1e-10&&collisionFree(T[j].q,l)){b=std::move(l);cost=d;parent=j;}
  }
  if(parent!=nearest)++parents;
  int i=int(T.size());T.push_back({w,parent,direction(b),cost,b,{}});T[parent].children.push_back(i);
  for(int j:near)if(j!=0 && j!=parent && cost+h(w,T[j].q)<T[j].cost-1e-10){
   auto l=path(w,T[j].q);if(l.empty())continue;double d=cost+charge(l,T[i].gear,flip);
   if(d>=T[j].cost-1e-10||!collisionFree(w,l))continue;
   auto& siblings=T[T[j].parent].children;siblings.erase(std::remove(siblings.begin(),siblings.end(),j),siblings.end());
   T[i].children.push_back(j);T[j].path=std::move(l);T[j].parent=i;T[j].gear=direction(T[j].path);T[j].cost=d;++rewires;
   // Recompute downstream costs, including the gear at each branch point.
   std::vector<int> stack={j};
   while(!stack.empty()){int f=stack.back();stack.pop_back();for(int y:T[f].children){
    T[y].cost=T[f].cost+charge(T[y].path,T[f].gear,flip);stack.push_back(y);
   }}
  }
  // The target is a fixed terminal vertex. It can use the same local RS edges.
  if(std::hypot(w[0]-e[0],w[1]-e[1])<=r){
   Path l=path(w,target);if(!l.empty()&&collisionFree(w,l)){
    if(first<0){first=it;firstT=secs();}goals.emplace_back(i,std::move(l));
   }
  }
 }
 double best=1e30;int id=-1;Path last;
 for(auto& z:goals){Node const& n=T[z.first];double cost=n.cost+charge(z.second,n.gear,flip);
  if(cost<best){best=cost;id=z.first;last=z.second;}}
 std::vector<int> chain;while(id>0){chain.push_back(id);id=T[id].parent;}
 Path result;
 for(auto i=chain.rbegin();i!=chain.rend();++i)result.insert(result.end(),T[*i].path.begin(),T[*i].path.end());
 result.insert(result.end(),last.begin(),last.end());
 plhs[0]=mxCreateDoubleMatrix(result.size(),2,mxREAL);double* out=mxGetPr(plhs[0]);
 for(size_t j=0;j<result.size();++j){out[j]=result[j].len;out[j+result.size()]=result[j].k;}
 double stats[]={double(iter),double(T.size()),double(parents),double(rewires),double(goals.size()),double(first),firstT,secs(),best};
 plhs[1]=mxCreateDoubleMatrix(1,9,mxREAL);std::copy(stats,stats+9,mxGetPr(plhs[1]));
}
