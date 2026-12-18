#include <stdio.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include "IpStdCInterface.h"
#include "interval.h"
#include "indices.h"
// Every point is evaluated at every knot. Only matching repeated inquiries
// at identical knot vectors share their exact value and analytic derivatives.
enum { N=400, D=399, NX=5*N+1, M=7*D+N, ZJ=D*NJ+3*N, ZH=D*NH+3*N };
static double vehicle[4],r[3],px[5000],py[5000],last[NX],pot[N],grad[3*N],hess[3*N];
static int pcount,evals;
static void all_points(const double *q){
 if(evals&&memcmp(last,q,sizeof(last))==0)return;
 memcpy(last,q,sizeof(last));evals++;
 for(int j=0;j<N;j++){
    const double a=q[5*j],b=q[5*j+1],theta=q[5*j+2],c=cos(theta),s=sin(theta);
    double best=-INFINITY,x=0.,y=0.,rx=0.;int axis=0;
    for(int k=0;k<pcount;k++){
        const double dx=px[k]-a,dy=py[k]-b;
        const double X=c*dx+s*dy,Y=c*dy-s*dx,R=(X<0.?r[1]:r[0]);
        const double fx=1.-fabs(X)/R,fy=1.-fabs(Y)/r[2],f=fx<fy?fx:fy;
        if(f>best){best=f;x=X;y=Y;rx=R;axis=fx<=fy;}
    }
    double gx=axis?((x<0.)-(x>0.))/rx:0.,gy=axis?0.:((y<0.)-(y>0.))/r[2];
    pot[j]=best;grad[3*j]=-c*gx+s*gy;grad[3*j+1]=-s*gx-c*gy;grad[3*j+2]=y*gx-x*gy;
    hess[3*j]=s*gx+c*gy;hess[3*j+1]=-c*gx+s*gy;hess[3*j+2]=-x*gx-y*gy;
 }
}
static bool f(int n,double*x,bool nx,double *value,void *data){*value=x[NX-1];return true;}
static bool df(int n,double*x,bool nx,double *value,void *data){memset(value,0,NX*sizeof(double));value[NX-1]=1;return true;}
static bool g(int n,double*x,bool nx,int m,double *out,void *data){
 double z[11];z[10]=x[NX-1];const double* arg[]={z,vehicle};
 for(int j=0;j<D;j++){memcpy(z,x+5*j,sizeof(double)*10);double* res[]={out+j*7};interval(arg,res,NULL,NULL,0);}
 all_points(x);memcpy(out+7*D,pot,sizeof(pot));return true;
}
static int idx(int j,int k){return k==10?NX-1:5*j+k;}
static bool jac(int n,double*x,bool nx,int m,int nnz,int*row,int*col,double *out,void *data){
 if(!out){
   for(int j=0;j<D;j++)for(int k=0;k<NJ;k++){row[j*NJ+k]=7*j+Jr[k];col[j*NJ+k]=idx(j,Jc[k]);}
   for(int j=0;j<N;j++)for(int k=0;k<3;k++){row[D*NJ+3*j+k]=7*D+j;col[D*NJ+3*j+k]=j*5+k;}
   return true;
 }
 double z[11];z[10]=x[NX-1];const double* arg[]={z,vehicle};
 for(int j=0;j<D;j++){memcpy(z,x+5*j,sizeof(double)*10);double* res[]={out+j*NJ};jac_interval(arg,res,NULL,NULL,0);}
 all_points(x);memcpy(out+D*NJ,grad,sizeof(grad));return true;
}
static bool H(int n,double*x,bool nx,double of,int m,double *lambda,bool nl,int nnz,int*row,int*col,double *out,void *data){
 if(!out){
   for(int j=0;j<D;j++)for(int k=0;k<NH;k++){row[j*NH+k]=idx(j,Hr[k]);col[j*NH+k]=idx(j,Hc[k]);}
   for(int j=0;j<N;j++)for(int k=0;k<3;k++){row[D*NH+3*j+k]=5*j+2;col[D*NH+3*j+k]=j*5+k;}
   return true;
 }
 double z[11];z[10]=x[NX-1];
 for(int j=0;j<D;j++){memcpy(z,x+5*j,sizeof(double)*10);const double* arg[]={z,vehicle,lambda+j*7};double* res[]={out+j*NH};hes_interval(arg,res,NULL,NULL,0);}
 all_points(x);for(int j=0;j<N;j++)for(int k=0;k<3;k++)out[D*NH+3*j+k]=hess[3*j+k]*lambda[7*D+j];return true;
}
int main(int argc,char**argv){
 FILE* input=fopen("input.txt","r");if(!input)return 10;
 double tlim,vl,pl,goal[3],q[NX],xl[NX],xu[NX],gl[M],gu[M]={0},obj,mu;
 int maxit;
 vehicle[0]=1./D;
 if(fscanf(input,"%d%d%lf%lf%lf%lf%lf%lf%lf%lf%lf%lf%lf%lf",&pcount,&maxit,&tlim,&vehicle[1],&vehicle[2],&vehicle[3],&vl,&pl,&r[0],&r[1],&r[2],goal,goal+1,goal+2)!=14||pcount>5000||pcount<1)return 11;
 for(int k=0;k<pcount;k++)if(fscanf(input,"%lf%lf",px+k,py+k)!=2)return 12;
 for(int k=0;k<NX;k++)if(fscanf(input,"%lf",q+k)!=1)return 13;
 fclose(input);
 for(int j=0;j<N;j++)for(int k=0;k<5;k++){int i=5*j+k;xu[i]=(k<3?1e20:k==3?vl:pl);xl[i]=-xu[i];}
 for(int k=0;k<5;k++){xl[k]=xu[k]=0;if(k<4)xl[NX-6+k]=xu[NX-6+k]=k<3?goal[k]:0;}
 xl[NX-1]=.05;xu[NX-1]=600;
 for(int k=0;k<M;k++)gl[k]=(k<7*D&&k%7<3)?0:-1e20;
 IpoptProblem p=CreateIpoptProblem(NX,xl,xu,M,gl,gu,ZJ,ZH,0,f,g,df,jac,H); if(!p)return 14;
 AddIpoptStrOption(p,"mu_strategy","adaptive");
 AddIpoptNumOption(p,"max_wall_time",tlim);AddIpoptNumOption(p,"bound_relax_factor",0);
 AddIpoptIntOption(p,"max_iter",maxit);AddIpoptNumOption(p,"tol",1e-7);
 AddIpoptNumOption(p,"acceptable_tol",1e-6);AddIpoptNumOption(p,"constr_viol_tol",1e-8);
 AddIpoptNumOption(p,"acceptable_constr_viol_tol",1e-8);AddIpoptNumOption(p,"bound_push",1e-5);
 AddIpoptNumOption(p,"bound_frac",1e-5);
 int rc=IpoptSolve(p,q,NULL,&obj,NULL,NULL,NULL,NULL);FreeIpoptProblem(p);
 FILE*out=fopen("answer.txt","w");if(!out)return 15;
 fprintf(out,"%d\n%d\n",rc,evals);for(int i=0;i<NX;i++)fprintf(out,"%.17g\n",q[i]);
 fclose(out);return 0;
}
