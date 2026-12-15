# Shi et al. (2019), Eqs. (1), (7), (9) and Appendix (11)-(12).
# Global Legendre-Gauss-Lobatto pseudospectral transcription.
param N integer>=3;param C integer>=3;param I{1..C,1..N};param ID{1..C,1..N};param M integer>=1;param NV{1..M} integer>=3;
param D{1..N,1..N};param tau{1..N};param weight{1..N};
param obstacle{m in 1..M,1..NV[m],1..2};param body{1..4,1..2};
param amax;param lw;param vmax;param phimax;param wmax;param boundary{1..6};
param epsilon>0;param delta>0;param max_time;
var tf>=.1,<=max_time;
var x{1..N};var y{1..N};var theta{1..N};var phi{1..N}>=-phimax,<=phimax;
var v{1..N}>=-vmax,<=vmax;var omega{1..N}>=-wmax,<=wmax;
var xc{1..C};var yc{1..C};var tc{1..C};
subject to interp_x{i in 1..C}:xc[i]=sum{j in 1..N}I[i,j]*x[j];
subject to interp_y{i in 1..C}:yc[i]=sum{j in 1..N}I[i,j]*y[j];
subject to interp_theta{i in 1..C}:tc[i]=sum{j in 1..N}I[i,j]*theta[j];
var bx{i in 1..C,j in 1..4}=xc[i]+body[j,1]*cos(tc[i])-body[j,2]*sin(tc[i]);
var body_y{i in 1..C,j in 1..4}=yc[i]+body[j,1]*sin(tc[i])+body[j,2]*cos(tc[i]);
var nu{i in 1..C,m in 1..M,1..3}>=-1,<=1;
subject to dual_mass{i in 1..C,m in 1..M}:nu[i,m,3]<=1-epsilon-delta;
subject to dual_obstacle{i in 1..C,m in 1..M,j in 1..NV[m]}:
 obstacle[m,j,1]*nu[i,m,1]+obstacle[m,j,2]*nu[i,m,2]+nu[i,m,3]>=0;
subject to dual_frame{i in 1..C,m in 1..M,j in 1..4}:
 bx[i,j]*nu[i,m,1]+body_y[i,j]*nu[i,m,2]+nu[i,m,3]<=-epsilon-delta;
minimize cost:tf+tf/2*sum{i in 1..N}weight[i]*v[i]^2;
subject to dx{i in 1..N}:sum{j in 1..N}D[i,j]*x[j]=tf/2*v[i]*cos(theta[i]);
subject to dy{i in 1..N}:sum{j in 1..N}D[i,j]*y[j]=tf/2*v[i]*sin(theta[i]);
subject to dt{i in 1..N}:sum{j in 1..N}D[i,j]*theta[j]=tf/2*v[i]*tan(phi[i])/lw;
subject to dp{i in 1..N}:sum{j in 1..N}D[i,j]*phi[j]=tf/2*omega[i];
subject to initial_x:x[1]=boundary[1];subject to initial_y:y[1]=boundary[2];subject to initial_theta:theta[1]=boundary[3];
subject to final_x:x[N]=boundary[4];subject to final_y:y[N]=boundary[5];subject to final_theta:theta[N]=boundary[6];
subject to initial_v:v[1]=0;subject to final_v:v[N]=0;subject to initial_phi:phi[1]=0;

# Common physical acceleration limit, imposed on the native LGL velocity polynomial.
subject to acceleration_bound{i in 1..N}: -amax <= 2/tf*sum{j in 1..N}D[i,j]*v[j] <= amax;

# Physical bounds at the same 300 collision configurations. Polynomial
# degree remains a method-owned basis parameter, not 300 global degrees.
subject to fine_phi{i in 1..C}: -phimax <= sum{j in 1..N}I[i,j]*phi[j] <= phimax;
subject to fine_v{i in 1..C}: -vmax <= sum{j in 1..N}I[i,j]*v[j] <= vmax;
subject to fine_w{i in 1..C}: -wmax <= sum{j in 1..N}I[i,j]*omega[j] <= wmax;
subject to fine_a{i in 1..C}: -amax <= 2/tf*sum{j in 1..N}ID[i,j]*v[j] <= amax;
