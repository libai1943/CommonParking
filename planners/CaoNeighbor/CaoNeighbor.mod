# Cao, Li and Deng, T-ITS (2025), trajectory optimization stage, Eqs. 12-20.
# P active (time node, obstacle) pairs, F active half-space normals.
param N integer >=3;param P integer >=1;param F integer >=3;
param idx{1..P} integer;param first{1..P} integer;param last{1..P} integer;
param A{1..F,1..2};param b{1..F};param g{1..4};
param lw;param vmax;param amax;param phimax;param wmax;param dmin;
param boundary{1..8};param tref;param h:=tref/(N-1);
param z{1..N,1..5};param wz>0;param wu>0;param wN>0;
var x{1..N};var y{1..N};var theta{1..N};var v{1..N} >= -vmax, <= vmax;
var phi{1..N} >= -phimax, <= phimax;var a{1..N-1} >= -amax, <= amax;
var omega{1..N-1} >=-wmax,<=wmax;
var lambda{1..F} >=0;var mu{1..P,1..4} >=0;
var err{i in 1..N}=(x[i]-z[i,1])^2+(y[i]-z[i,2])^2+(theta[i]-z[i,3])^2+(v[i]-z[i,4])^2+(phi[i]-z[i,5])^2;
minimize cost: sum{i in 1..N-1}(wz*err[i]+wu*(omega[i]^2+a[i]^2))+wN*err[N];
subject to dx{i in 1..N-1}:x[i+1]=x[i]+h*v[i]*cos(theta[i]);
subject to dy{i in 1..N-1}:y[i+1]=y[i]+h*v[i]*sin(theta[i]);
subject to dt{i in 1..N-1}:theta[i+1]=theta[i]+h*v[i]*tan(phi[i])/lw;
subject to dv{i in 1..N-1}:v[i+1]=v[i]+h*a[i];
subject to steering_flow{i in 1..N-1}:phi[i+1]=phi[i]+h*omega[i];
subject to initial_steering:phi[1]=0;
subject to start_x:x[1]=boundary[1];subject to start_y:y[1]=boundary[2];
subject to start_theta:theta[1]=boundary[3];subject to start_v:v[1]=boundary[4];
subject to goal_x:x[N]=boundary[5];subject to goal_y:y[N]=boundary[6];
subject to goal_theta:theta[N]=boundary[7];subject to goal_v:v[N]=boundary[8];
var nx{p in 1..P}=sum{r in first[p]..last[p]} A[r,1]*lambda[r];
var ny{p in 1..P}=sum{r in first[p]..last[p]} A[r,2]*lambda[r];
subject to dual_x{p in 1..P}:
 mu[p,1]-mu[p,2]+cos(theta[idx[p]])*nx[p]+sin(theta[idx[p]])*ny[p]=0;
subject to dual_y{p in 1..P}:
 mu[p,3]-mu[p,4]-sin(theta[idx[p]])*nx[p]+cos(theta[idx[p]])*ny[p]=0;
subject to normal_unit{p in 1..P}: nx[p]^2+ny[p]^2<=1;
subject to separation{p in 1..P}:
 -sum{k in 1..4}g[k]*mu[p,k]+sum{r in first[p]..last[p]}(A[r,1]*x[idx[p]]+A[r,2]*y[idx[p]]-b[r])*lambda[r]>=dmin;
