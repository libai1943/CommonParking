/* Receding-horizon, bounded bicycle NMPC. All optimization and the
 * prediction model here refer to the feedback controller, not the planner.
 * Single shooting with a box-constrained iterative LQR backward sweep.
 * State = x,y,yaw,v,steer,previous acceleration,previous steering rate. */
#include <math.h>
#include <string.h>
#ifdef _WIN32
#define EXPORT __declspec(dllexport)
#else
#define EXPORT
#endif
#define N 20
#define FINE 100
#define GRID (N*FINE)
#define X 7
#define M 9
#define FOR(i,n) for(int i=0;i<(n);++i)
typedef struct {
 double h,first,L,vm,pm,am,wm,q[5],u,du,end;
 int free_from,stop,sign;
} Model;

static inline double clip(double x,double lo,double hi){return x<lo?lo:(x>hi?hi:x);}
static void step(const double *x,const double *u,double h,double L,double *y,double (*J)[M]){
 double dv=h*u[0],dp=h*u[1],v[3]={x[3],x[3]+dv/2,x[3]+dv};
 double k[3]={tan(x[4])/L,tan(x[4]+dp/2)/L,tan(x[4]+dp)/L};
 double w[3];FOR(i,3) w[i]=v[i]*k[i];
 double a[4]={x[2],x[2]+h*w[0]/2,x[2]+h*w[1]/2,x[2]+h*w[1]};
 const int l[4]={0,1,1,2}; const double weights[4]={1.,2.,2.,1.};
 double co[4],si[4];y[0]=x[0];y[1]=x[1];
 FOR(i,4){
  co[i]=cos(a[i])*weights[i]*h/6;si[i]=sin(a[i])*weights[i]*h/6;
  y[0]+=v[l[i]]*co[i];y[1]+=v[l[i]]*si[i];
 }
 y[2]=x[2]+h*(w[0]+4*w[1]+w[2])/6;y[3]=v[2];y[4]=x[4]+dp;y[5]=u[0];y[6]=u[1];
 if(!J)return;
 memset(J,0,sizeof(double)*X*M);FOR(i,5)J[i][i]=1.;
 J[3][7]=J[4][8]=h;J[5][7]=J[6][8]=1.;
 const int cols[5]={2,3,4,7,8};
 FOR(m,5){
  int j=cols[m]; double dvj[3],dw[3];
  FOR(i,3){
   dvj[i]=(j==3)+(j==7)*i*h*.5;
   double dphi=(j==4)+(j==8)*i*h*.5;
   dw[i]=dvj[i]*k[i]+v[i]*(1/L+L*k[i]*k[i])*dphi;
  }
  double da[4]={0,h*dw[0]/2,h*dw[1]/2,h*dw[1]};
  FOR(i,4){
   double d=v[l[i]]*(da[i]+(j==2));
   J[0][j]+=dvj[l[i]]*co[i]-d*si[i];J[1][j]+=dvj[l[i]]*si[i]+d*co[i];
  }
  J[2][j]+=h*(dw[0]+4*dw[1]+dw[2])/6;
 }
}
static void bounds(const Model *m,int stage,const double *x,double h,double *lo,double *hi,int *ls,int *hs){
 double mn[2]={m->sign>0?0:-m->vm,-m->pm},mx[2]={m->sign>0?m->vm:0,m->pm};
 double lim[2]={m->am,m->wm};
 /* |v_next| <= amax * remaining time makes the last v=0 attainable
  * on both sides of every cusp. The final speed interval is a singleton. */
 if(m->stop){
   double cap=(N-1-stage)*m->h*m->am;
   if(m->sign>0)mx[0]=fmin(mx[0],cap);else mn[0]=fmax(mn[0],-cap);
 }
 FOR(i,2){
  lo[i]=(mn[i]-x[3+i])/h;hi[i]=(mx[i]-x[3+i])/h;
  ls[i]=lo[i]>-lim[i];hs[i]=hi[i]<lim[i];
  if(!ls[i])lo[i]=-lim[i];if(!hs[i])hi[i]=lim[i];
 }
 if(lo[0]>hi[0] && lo[0]-hi[0]<1e-8)hi[0]=lo[0];
}
static double weight(const Model *m,int i,int j){
 if(j==4 && i>=m->free_from)return 0.;
 return m->q[j]*(i==N?m->end:1.);
}
/* Each block has 100 shooting intervals. The reference is sampled at
 * all 2001 knots. A block holds its two inputs constant. The fixed-size
 * backward pass uses the RK4 block Jacobian as a local approximation.
 * Only the dense nonlinear rollout decides whether a step is accepted. */
static double fine_block(const Model *m,const double *x,const double *u,
                         const double *ref,double h,double *y,double *moment){
 double d=h/FINE,px=x[0],py=x[1],psi=x[2],v=x[3],phi=x[4],dv=d*u[0],dp=d*u[1];
 double c=cos(psi),s=sin(psi),tt=tan(phi+.5*dp),jump=tan(dp),cost=0.;
 FOR(k,10)moment[k]=0.;
 FOR(j,FINE){
   double vm=v+.5*dv,ds=vm*d,yaw=ds*tt/m->L,half=.5*yaw,sq=half*half;
   /* |yaw|<=0.000753 rad at vehicle limits. Midpoint orientation and
    * steering use small increments with trigonometric addition. */
   double si=half*(1.-sq/6.),co=1.-sq*(.5-sq/24.);
   double cm=c*co-s*si,sm=s*co+c*si;
   px+=ds*cm;py+=ds*sm;psi+=yaw;
   c=cm*co-sm*si;s=sm*co+cm*si;
   tt=(tt+jump)/(1.-tt*jump);
   v=clip(x[3]+(j+1)*dv,m->sign>0?0:-m->vm,m->sign>0?m->vm:0);
   phi=clip(x[4]+(j+1)*dp,-m->pm,m->pm);
   const double *r=ref+5*(j+1);
   double dx=px-r[0],dy=py-r[1],da=psi-r[2],e=v-r[3],p=phi-r[4];
   double err[5]={dx,dy,da,e,p},s1=(j+1.)/FINE;
   FOR(k,5){moment[k]+=(1.-s1)*err[k];moment[k+5]+=s1*err[k];}
   cost+=m->q[0]*dx*dx+m->q[1]*dy*dy+m->q[2]*da*da+m->q[3]*e*e+m->q[4]*p*p;
 }
 y[0]=px;y[1]=py;y[2]=psi;
 y[3]=clip(x[3]+h*u[0],m->sign>0?0:-m->vm,m->sign>0?m->vm:0);
 y[4]=clip(x[4]+h*u[1],-m->pm,m->pm);y[5]=u[0];y[6]=u[1];
 return cost/FINE;
}
static double rollout(const Model *m,const double *ref,double x[][X],double u[][2],
                      double base[][X],double old[][2],double du[][2],double K[][2][X],double alpha,double moments[][10]){
 double cost=0.;
 FOR(i,N+1){
  if(i==N){
   FOR(j,5){double e=x[i][j]-ref[5*GRID+j];cost+=weight(m,N,j)*e*e;}
   break;
  }
  double h=i?m->h:m->first;double lo[2],hi[2];int l[2],r[2];bounds(m,i,x[i],h,lo,hi,l,r);
  FOR(k,2){
   double v=old[i][k];
   if(base){
    v+=alpha*du[i][k];
    FOR(j,X)v+=K[i][k][j]*(x[i][j]-base[i][j]);
   }
   v=clip(v,lo[k],hi[k]);u[i][k]=v;
   double d=v-x[i][5+k];cost+=m->u*v*v+m->du*d*d;
  }
  cost+=fine_block(m,x[i],u[i],ref+i*FINE*5,h,x[i+1],moments[i]);
 }
 return cost;
}
static void backward(const Model *m,const double *ref,double x[][X],double u[][2],
                     double du[][2],double K[][2][X],double lambda,double moments[][10]){
 double P[X][X]={{0}},p[X]={0};
 FOR(j,5){P[j][j]=weight(m,N,j);p[j]=P[j][j]*(x[N][j]-ref[5*GRID+j]);}
 for(int i=N-1;i>=0;--i){
  double h=i?m->h:m->first,J[X][M],y[X],PJ[X][M]={{0}},G[M][M]={{0}},g[M]={0};
  step(x[i],u[i],h,m->L,y,J);
  FOR(a,X)FOR(b,X)FOR(k,M)PJ[a][k]+=P[a][b]*J[b][k];
  FOR(k,M)FOR(a,X){
   g[k]+=J[a][k]*p[a];
   FOR(l,M)G[k][l]+=J[a][k]*PJ[a][l];
  }
  /* Project all within-block residuals onto the two endpoint variations.
   * For s=1/FINE,...,1 use (1-s) dx_left + s dx_right locally.
   * The forward line search always re-evaluates the nonlinear fine grid. */
  const double sr=(FINE+1.)/(2.*FINE),rr=(FINE+1.)*(2.*FINE+1.)/(6.*FINE*FINE);
  const double ll=1.-2.*sr+rr,lr=sr-rr;
  FOR(k,5){
    double w=m->q[k];g[k]+=w*moments[i][k]/FINE;G[k][k]+=w*ll;
    FOR(a,M){
      double wa=w*J[k][a];
      g[a]+=wa*moments[i][k+5]/FINE;
      G[a][k]+=wa*lr;G[k][a]+=wa*lr;
      FOR(b,M)G[a][b]+=wa*rr*J[k][b];
    }
  }
  FOR(k,2){
   double d=u[i][k]-x[i][5+k];g[k+5]-=m->du*d;g[7+k]+=m->u*u[i][k]+m->du*d;
   G[5+k][5+k]+=m->du;G[7+k][7+k]+=m->u+m->du+lambda;
   G[5+k][7+k]-=m->du;G[7+k][5+k]-=m->du;
  }
  double a=G[7][7],b=G[7][8],c=G[8][8],det=a*c-b*b;
  double lo[2],hi[2];int ls[2],hs[2];bounds(m,i,x[i],h,lo,hi,ls,hs);
  FOR(k,2){lo[k]-=u[i][k];hi[k]-=u[i][k];}
  /* Minimize the two-dimensional local quadratic over its rectangle. */
  double best=1e200;int act[2]={0};
  for(int s=-1;s<=1;s++)for(int t=-1;t<=1;t++){
   double d=s<0?lo[0]:hi[0],e=t<0?lo[1]:hi[1];
   if(!s&&!t){d=(b*g[8]-c*g[7])/det;e=(b*g[7]-a*g[8])/det;}
   else if(!s)d=-(g[7]+b*e)/a;
   else if(!t)e=-(g[8]+b*d)/c;
   if(d<lo[0]-1e-10||d>hi[0]+1e-10||e<lo[1]-1e-10||e>hi[1]+1e-10)continue;
   double val=d*(2*g[7]+a*d)+e*(2*g[8]+c*e)+2*b*d*e;
   if(val<best){best=val;du[i][0]=d;du[i][1]=e;act[0]=s;act[1]=t;}
  }
  FOR(k,X){
   double l=G[7][k],r=G[8][k];
   double d=(k==3 && (act[0]<0?ls[0]:hs[0]))?-1/h:0.;
   double e=(k==4 && (act[1]<0?ls[1]:hs[1]))?-1/h:0.;
   if(!act[0]&&!act[1]){d=(b*r-c*l)/det;e=(b*l-a*r)/det;}
   else if(!act[0])d=-(l+b*e)/a;
   else if(!act[1])e=-(r+b*d)/c;
   K[i][0][k]=d;K[i][1][k]=e;
  }
  FOR(k,X){
   p[k]=g[k];
   FOR(l,X)P[k][l]=G[k][l];
   FOR(r,2){
    double t=g[7+r];FOR(j,2)t+=G[7+r][7+j]*du[i][j];
    p[k]+=G[k][7+r]*du[i][r]+K[i][r][k]*t;
    FOR(l,X){
     double a=G[7+r][l];FOR(j,2)a+=G[7+r][7+j]*K[i][j][l];
     P[k][l]+=G[k][7+r]*K[i][r][l]+K[i][r][k]*a;
    }
   }
  }
  FOR(k,X)for(int l=0;l<k;l++)P[k][l]=P[l][k]=.5*(P[k][l]+P[l][k]);
 }
}
EXPORT int dense_steps(void){return GRID;}
EXPORT double solve_mpc(double *config,double *start,double *ref,double *sequence,int nit){
 Model model={0};Model *m=&model;
 m->h=config[0];m->first=config[1];m->L=config[2];m->vm=config[3];m->pm=config[4];
 m->am=config[5];m->wm=config[6];FOR(k,5)m->q[k]=config[7+k];m->u=config[12];
 m->du=config[13];m->end=config[14];m->free_from=(int)config[15];m->stop=(int)config[16];m->sign=(int)config[17];
 double x[N+1][X],u[N][2],xx[N+1][X],uu[N][2],du[N][2],K[N][2][X];
 memcpy(x[0],start,sizeof(x[0]));memcpy(xx[0],start,sizeof(xx[0]));
 double moments[N][10],next_moments[N][10];
 double cost=rollout(m,ref,x,u,0,(double (*)[2])sequence,0,0,0,moments),lambda=1e-7;
 FOR(it,nit){
  backward(m,ref,x,u,du,K,lambda,moments);
  double prev=cost;
  for(double alpha=1.;alpha>=.125;alpha*=.5){
   double newcost=rollout(m,ref,xx,uu,x,u,du,K,alpha,next_moments);
   if(newcost<cost){memcpy(moments,next_moments,sizeof(moments));memcpy(u,uu,sizeof(u));memcpy(x,xx,sizeof(x));cost=newcost;break;}
  }
  if(prev-cost<1e-7*(1+prev))break;
 }
 memcpy(sequence,u,sizeof(u));return cost;
}
