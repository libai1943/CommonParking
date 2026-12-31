// Guo et al. RAS 2026. Fixed-target, static branch of Secs. 2 and 4.
#include "arc_geometry.hpp"
#include <cstdint>
#include <unordered_map>
#include <queue>
namespace {
struct Arc{double len,k;};
using Path=std::vector<Arc>;
Pose advance(Pose q,Arc a){
 const double s=a.len,h=q[2],t=h+s*a.k;
 if(std::abs(a.k)<1.e-10){q[0]+=s*std::cos(h);q[1]+=s*std::sin(h);}
 else {q[0]+=(std::sin(t)-std::sin(h))/a.k;q[1]+=(std::cos(h)-std::cos(t))/a.k;}
 q[2]=wrap(t);return q;
}
// A straight sweep is exactly one longer oriented rectangle. SAT tests
// all rotated body and polygon edge normals, including oblique walls.
bool sweepLine(const Geometry& g,Pose q,double ds){
 const P a{std::cos(q[2]),std::sin(q[2])},b{-a.y,a.x};
 P centre=P{q[0],q[1]}+a*((ds+g.front-g.rear)/2.);
 double x=(std::abs(ds)+g.front+g.rear)/2.,y=g.half;
 double ex=x*std::abs(a.x)+y*std::abs(b.x),ey=x*std::abs(a.y)+y*std::abs(b.y);
 Box box;box.add({centre.x-ex,centre.y-ey});box.add({centre.x+ex,centre.y+ey});
 for(size_t j=0;j<g.obstacles.size();++j){
  if(box.disjoint(g.boxes[j]))continue;
  const auto& obs=g.obstacles[j];
  auto apart=[&](P v,double h){
   double lo=1e300,hi=-1e300;
   for(P p:obs){double t=dot(p-centre,v);lo=std::min(lo,t);hi=std::max(hi,t);}
   return lo>h+1e-10||hi<-h-1e-10;
  };
  if(apart(a,x)||apart(b,y))continue;
  bool separated=false;
  for(size_t i=0;i<obs.size();++i){
   P d=obs[(i+1)%obs.size()]-obs[i],n={-d.y,d.x};
   if(apart(n,x*std::abs(dot(n,a))+y*std::abs(dot(n,b)))){separated=true;break;}
  }
  if(!separated)return false;
 }
 return true;
}
void need(bool q){if(!q)mexErrMsgIdAndTxt("Strategy:Arguments","Incorrect solver input");}
struct Turn{ double d,len;P end;Path arcs;Pose middle; };
Turn spiral(double a,double k,double ramp,int bins){
 double t=std::abs(a);
 if(t<1e-8)return {a,0,{0,0},{}};
 double u=std::min(1.0,std::sqrt(t/(k*ramp)));
 double r=ramp*u,l=std::max(0.,t/(k*u)-r),b=std::copysign(k*u,a);
 Path A;
 for(int i=0;i<bins;++i)A.push_back({r/bins,b*(i+.5)/bins});
 if(l>1.e-9)A.push_back({l,b});
 for(int i=bins-1;i>=0;--i)A.push_back({r/bins,b*(i+.5)/bins});
 Pose z={0,0,0},mid=z;int n=0;for(auto arc:A){z=advance(z,arc);if(++n==bins)mid=advance(z,{l/2,b});}
 return {a,2*r+l,{z[0],z[1]},A,mid};
}
struct Spec{int phase;std::vector<int> turns;std::vector<int> straights;};
bool allowed(double l,int gear){
 return gear!=0&&std::abs(l)<=14.00001&&(gear==2||gear*l>=-1.e-8);
}
}
#ifdef _WIN32
#define D_EXPORT __declspec(dllexport)
#else
#define D_EXPORT
#endif
extern "C" D_EXPORT void mexFunction(int nlhs,mxArray *plhs[],int nrhs,const mxArray *prhs[]){
 need((nrhs==4||nrhs==5)&&nlhs==2&&mxIsDouble(prhs[0])&&mxIsDouble(prhs[1])&&mxIsCell(prhs[2])&&mxIsDouble(prhs[3]));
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

 double kmax=p[3],ramp=p[4],dh=p[5]*pi/180,dline=p[6],cap=p[7],maxturn=p[8]*pi/180;
 int bins=int(p[9]),levels=int(p[10]);need(kmax>0&&ramp>0&&dh>0&&dline>0&&bins>0&&levels>=1);
 // The signs specify direction of each curve. Line entries 0 omit a
 // straight, +/-1 select its gear and 2 allow either adjacent gear at cusps.
 std::vector<Spec> bank={
  {1,{-1},{-1,-1}}, {1,{-1,-1},{-1,-1,-1}},
  {2,{-1},{1,-1}}, {2,{-1,-1},{1,-1,-1}},
  {2,{1,-1},{1,2,-1}}, {2,{1,-1,-1},{0,2,-1,-1}},
  {2,{1,1,-1},{1,0,2,-1}},
  {3,{-1,1,-1},{-1,2,0,-1}}, {3,{-1,1,-1},{-1,0,2,-1}},
  {3,{1,-1,1,-1},{1,2,0,0,-1}}, {3,{1,-1,1,-1},{0,2,2,0,-1}},
  {3,{1,-1,1,-1},{0,2,0,2,-1}}, {3,{1,-1,-1,1},{0,2,0,2,-1}},
  {4,{-1,-1,-1},{-1,-1,0,-1}}, {4,{-1,-1,-1},{0,-1,-1,-1}},
  {4,{1,1,-1,-1},{1,0,2,0,-1}}, {4,{-1,-1,-1,-1},{-1,0,-1,0,-1}},
  {4,{1,-1,-1,-1},{0,2,-1,0,-1}}, {4,{1,1,1,-1},{0,1,0,2,-1}}
 };
 double best=1.e30,est=0,generated=0,tested=0,nets=0,selR=0,selPhase=0,selPattern=0,selJ=0,selTurns=0,selD=0;
 bool timeout=false; Path solution;std::vector<double> saved;
 auto began=std::chrono::steady_clock::now();auto secs=[&](){return std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count();};
 auto stats=[&](){
  std::vector<double> fields={est,generated,tested,nets,selR,selPhase,selPattern,selJ,selTurns,selD,best,secs(),double(timeout)};
  fields.insert(fields.end(),saved.begin(),saved.end());
  mxArray* record=mxCreateDoubleMatrix(1,fields.size(),mxREAL);
  std::copy(fields.begin(),fields.end(),mxGetPr(record));
  return record;
 };
 double delta=wrap(e[2]-s[2]);int m=int(std::floor(maxturn/dh+1e-6));
 for(int phase=1;phase<=4&&solution.empty()&&!timeout;++phase)for(int lev=0;lev<levels&&!timeout;++lev){
  double k=kmax/(1+.075*lev);std::vector<Turn> ordinary,finals;
  for(int j=-m;j<=m;++j)ordinary.push_back(spiral(dh*j,k,ramp,bins));
  for(int j=-3*m;j<=3*m;++j){double ang=delta-dh*j;finals.push_back(std::abs(ang)>maxturn+1.e-9?Turn{0,0,{0,0},{}}:spiral(ang,k,ramp,bins));}
  int pattern=0;
  for(const Spec& sp:bank){
   ++pattern;if(sp.phase!=phase||timeout)continue;
   int n=int(sp.turns.size());const Turn* A[4];P D[5],E[4];
   auto angles=[&](auto&& rec,int j,int sum,double already)->void{
    if(timeout)return;
    if(j<n-1){
     for(int b=-m;b<=m;++b){
      if(!b)continue;A[j]=&ordinary[b+m];
      if(already+A[j]->len<best)rec(rec,j+1,sum+b,already+A[j]->len);
     }
     return;
    }
    ++est;if(int(est)%512==0&&secs()>cap){timeout=true;return;}
    A[n-1]=&finals[sum+3*m];if(A[n-1]->len==0)return;
    double h=s[2],len=0;P needXY={e[0]-s[0],e[1]-s[1]};int ix[3],nl=0;
    for(int a=0;a<=n;++a){
     D[a]={std::cos(h),std::sin(h)};if(sp.straights[a])ix[nl++]=a;
     if(a<n){E[a]=rotate(A[a]->end,h)*sp.turns[a];needXY=needXY-E[a];len+=A[a]->len;h+=A[a]->d;}
    }
    if(len>=best||len>42)return;
    int a=ix[0],b=ix[1],c=nl==3?ix[2]:-1;
    if(c>=0){
     if(std::abs(cross(D[a],D[b]))<std::abs(cross(D[a],D[c])))std::swap(b,c);
     if(std::abs(cross(D[a],D[b]))<std::abs(cross(D[c],D[b])))std::swap(a,c);
    }
    double v=cross(D[a],D[b]);if(std::abs(v)<1.e-7)return;
    // The target position is affine in the straight lengths. Solve two
    // of them directly and enumerate the remaining scalar if present.
    int nline=c<0?0:int(14/dline),lo=0,hi=0;
    if(c>=0){lo=sp.straights[c]==1?0:-nline;hi=sp.straights[c]==-1?0:nline;}
    for(int id=lo;id<=hi;++id){
     double line[5]={};P u=needXY;if(c>=0){line[c]=dline*id;u=u-D[c]*line[c];}
     line[a]=cross(u,D[b])/v;line[b]=cross(D[a],u)/v;
     if(!allowed(line[a],sp.straights[a])||!allowed(line[b],sp.straights[b]))continue;
     double L=len+std::abs(line[a])+std::abs(line[b])+std::abs(dline*id);if(L>42||L>=best)continue;
     ++generated;int nd=0,parts=0,last=0;
     auto count=[&](int gear,int num){parts+=num;if(last&&gear!=last)++nd;last=gear;};
     for(int v=0;v<=n;++v){
      if(std::abs(line[v])>1.e-7)count(line[v]>0?1:-1,1);
      if(v<n)count(sp.turns[v],A[v]->arcs.size()==size_t(2*bins)?2:3);
     }
     // Eqs. (33)-(35): common nominal speed 1 m/s, no moving-obstacle wait.
     double value=L+1.5*nd+.08*parts;if(value>=best)continue;++tested;
     Pose q=root;bool free=true;
     for(int v=0;v<=n&&free;++v){
      if(std::abs(line[v])>1.e-7){if(!sweepLine(g,q,line[v])){free=false;break;}q=advance(q,{line[v],0});}
      if(v<n){Pose Q=A[v]->middle;P p=rotate({Q[0],Q[1]},q[2])*sp.turns[v];
      if(!sweepLine(g,{q[0]+p.x,q[1]+p.y,q[2]+Q[2]},0.)){free=false;break;}q[0]+=E[v].x;q[1]+=E[v].y;q[2]+=A[v]->d;if(!sweepLine(g,q,0.))free=false;}
     }
     if(!free)continue;
     ++nets;
     Path out;q=root;
     for(int v=0;v<=n&&free;++v){
      if(std::abs(line[v])>1.e-7){Arc z{line[v],0};q=advance(q,z);out.push_back(z);}
      if(v<n)for(auto x:A[v]->arcs){
       Arc z={x.len*sp.turns[v],x.k*sp.turns[v]};
       if(!g.free(q,z.len,z.k)){free=false;break;}
       q=advance(q,z);out.push_back(z);
      }
     }
     if(free&&std::hypot(q[0]-e[0],q[1]-e[1])<1.e-6&&std::abs(wrap(q[2]-e[2]))<1.e-7){
      best=value;solution=out;selR=1/k;selPhase=phase;selPattern=pattern;selJ=parts;selTurns=nd;selD=L;
      saved.clear();for(int j=0;j<=n;++j){saved.push_back(line[j]);if(j<n){saved.push_back(sp.turns[j]);saved.push_back(A[j]->d);}}
      if(nrhs==5 && secs()<=cap){
       // Only MATLAB's corrected continuous-curvature export can be retained.
       mxArray* args[]={const_cast<mxArray*>(prhs[4]),stats()};
       int status=mexCallMATLAB(0,nullptr,2,args,"feval");
       mxDestroyArray(args[1]);
       need(status==0);
      }
     }
    }
   };
   angles(angles,0,0,0);
  }
 }
 if(timeout)solution.clear();
 plhs[0]=mxCreateDoubleMatrix(solution.size(),2,mxREAL);double* out=mxGetPr(plhs[0]);
 for(size_t j=0;j<solution.size();++j){out[j]=solution[j].len;out[j+solution.size()]=solution[j].k;}
 plhs[1]=stats();
}
