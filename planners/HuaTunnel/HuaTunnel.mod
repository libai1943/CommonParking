# Hua et al., T-ITS (2024), Eqs. (7), (13)-(16).
param N integer >= 3;param D integer >= 1;
param lw;param vmax;param amax;param phimax;param wmax;param max_time;
param weight_energy;param weight_penalty;
param boundary{1..6};param offset{1..D,1..2};param box{1..N,1..D,1..3};
var tf >= .1, <= max_time;
var x{1..N};var y{1..N};var theta{1..N};
var v{1..N} >= -vmax, <= vmax;var phi{1..N} >= -phimax, <= phimax;
var a{1..N} >= -amax, <= amax;var w{1..N} >= -wmax, <= wmax;
set AX within {2..N,1..D}; set AY within {2..N,1..D};
var ux{(i,j) in AX}; var uy{(i,j) in AY};
var cx{i in 1..N,j in 1..D}=if (i,j) in AX then ux[i,j] else x[i]+offset[j,1]*cos(theta[i])-offset[j,2]*sin(theta[i]);
var cy{i in 1..N,j in 1..D}=if (i,j) in AY then uy[i,j] else y[i]+offset[j,1]*sin(theta[i])+offset[j,2]*cos(theta[i]);
var h=tf/(N-1);
var dynamic_penalty=h*sum{i in 1..N-1}(
 ((x[i+1]-x[i])/h-v[i]*cos(theta[i]))^2+
 ((y[i+1]-y[i])/h-v[i]*sin(theta[i]))^2+
 ((theta[i+1]-theta[i])/h-v[i]*tan(phi[i])/lw)^2+
 ((v[i+1]-v[i])/h-a[i])^2+((phi[i+1]-phi[i])/h-w[i])^2);
var geometry_penalty=h*sum{i in 2..N,j in 1..D}(
 (cx[i,j]-x[i]-offset[j,1]*cos(theta[i])+offset[j,2]*sin(theta[i]))^2+
 (cy[i,j]-y[i]-offset[j,1]*sin(theta[i])-offset[j,2]*cos(theta[i]))^2);
var heading_penalty=(sin(theta[N])-sin(boundary[6]))^2+(cos(theta[N])-cos(boundary[6]))^2;
var tt{i in 2..N,j in 1..D}=(ux[i,j]-box[i,j,1])^2+(uy[i,j]-box[i,j,2])^2-box[i,j,3]^2;
var tunnel_penalty=h*sum{i in 2..N,j in 1..D}(if tt[i,j]>0 then tt[i,j]^2 else 0);
var infeasibility=dynamic_penalty+geometry_penalty+heading_penalty+tunnel_penalty;
var nominal_cost=tf+weight_energy*h*sum{i in 1..N-1}(a[i]^2+(v[i]*w[i])^2);
minimize compound_cost:
 tf/weight_penalty
 + sum{i in 1..N-1} weight_energy*h/weight_penalty*(a[i]^2+(v[i]*w[i])^2)
 + sum{i in 1..N-1} h*(
 ((x[i+1]-x[i])/h-v[i]*cos(theta[i]))^2+
 ((y[i+1]-y[i])/h-v[i]*sin(theta[i]))^2+
 ((theta[i+1]-theta[i])/h-v[i]*tan(phi[i])/lw)^2+
 ((v[i+1]-v[i])/h-a[i])^2+((phi[i+1]-phi[i])/h-w[i])^2)
 + sum{(i,j) in AX} h*(ux[i,j]-x[i]-offset[j,1]*cos(theta[i])+offset[j,2]*sin(theta[i]))^2
 + sum{(i,j) in AY} h*(uy[i,j]-y[i]-offset[j,1]*sin(theta[i])-offset[j,2]*cos(theta[i]))^2
 + (sin(theta[N])-sin(boundary[6]))^2+(cos(theta[N])-cos(boundary[6]))^2
 + sum{(i,j) in AX} h*(if tt[i,j]>0 then tt[i,j]^2 else 0);
subject to start_x:x[1]=boundary[1];subject to start_y:y[1]=boundary[2];
subject to start_theta:theta[1]=boundary[3];
subject to finish_x:x[N]=boundary[4];subject to finish_y:y[N]=boundary[5];
subject to start_v:v[1]=0;subject to finish_v:v[N]=0;
subject to start_phi:phi[1]=0;
subject to start_a:a[1]=0;subject to finish_a:a[N]=0;
subject to start_w:w[1]=0;subject to finish_w:w[N]=0;
