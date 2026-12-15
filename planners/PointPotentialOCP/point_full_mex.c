#include "mex.h"
#include <math.h>
/* Evaluate every perimeter point at every knot. Use the same ties as
   SignedPotential.m. No point culling or branch holding across iterations. */
void mexFunction(int nlhs,mxArray *plhs[],int nrhs,const mxArray *prhs[]){
    if(nlhs<2||nlhs>3||nrhs!=3||mxGetM(prhs[0])!=3||mxGetN(prhs[1])!=2||mxGetNumberOfElements(prhs[2])!=3)
      mexErrMsgIdAndTxt("ppocp:invalid","Expected (3 x knots, points x 2, 3 bounds) -> [P,g,H]");
    const mwSize N=mxGetN(prhs[0]),M=mxGetM(prhs[1]);
    const double *q=mxGetPr(prhs[0]),*P=mxGetPr(prhs[1]),*r=mxGetPr(prhs[2]);
    plhs[0]=mxCreateDoubleMatrix(1,N,mxREAL);
    plhs[1]=mxCreateDoubleMatrix(3,N,mxREAL);
    if(nlhs>2)plhs[2]=mxCreateDoubleMatrix(3,N,mxREAL);
    double *value=mxGetPr(plhs[0]),*g=mxGetPr(plhs[1]),*H=nlhs>2?mxGetPr(plhs[2]):0;
    for(mwSize j=0;j<N;j++){
        const double a=q[3*j],b=q[3*j+1],theta=q[3*j+2],c=cos(theta),s=sin(theta);
        double best=-INFINITY,x=0.,y=0.,rx=0.;int axis=0;
        for(mwSize k=0;k<M;k++){
            const double dx=P[k]-a,dy=P[M+k]-b;
            const double X=c*dx+s*dy,Y=c*dy-s*dx,R=(X<0.?r[1]:r[0]);
            const double fx=1.-fabs(X)/R,fy=1.-fabs(Y)/r[2],f=fx<fy?fx:fy;
            if(f>best){best=f;x=X;y=Y;rx=R;axis=fx<=fy;}
        }
        double gx=axis?((x<0.)-(x>0.))/rx:0.,gy=axis?0.:((y<0.)-(y>0.))/r[2];
        value[j]=best;g[3*j]=-c*gx+s*gy;g[3*j+1]=-s*gx-c*gy;g[3*j+2]=y*gx-x*gy;
        if(H){H[3*j]=s*gx+c*gy;H[3*j+1]=-c*gx+s*gy;H[3*j+2]=-x*gx-y*gy;}
    }
}
