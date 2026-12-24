# Adapted from the user-supplied Triangle21/NLP.mod. Multiple polygons share the same area constraints.
param BasicParameters{i in {1..19}};
param lw      := BasicParameters[1];
param lf      := BasicParameters[2];
param lr      := BasicParameters[3];
param lb      := BasicParameters[4];
param vmax    := BasicParameters[5];
param vmin    := BasicParameters[6];
param amax    := BasicParameters[7];
param amin    := BasicParameters[8];
param phimax  := BasicParameters[9];
param wmax    := BasicParameters[10];
param nfe     := BasicParameters[11];
param ngrids  := BasicParameters[12];
param x0      := BasicParameters[13];
param y0      := BasicParameters[14];
param theta0  := BasicParameters[15];
param xf      := BasicParameters[16];
param yf      := BasicParameters[17];
param thetaf  := BasicParameters[18];
param M integer >=1;
param first{1..M} integer;param last{1..M} integer;param following{1..ngrids} integer;
param area{1..M};param area_epsilon default 0.01;

var tf >= 0.1;
var hi = tf / (nfe - 1);
param Obstacle{i in {1..ngrids}, k in {1..2}};

var x{i in {1..nfe}};
var y{i in {1..nfe}};
var theta{i in {1..nfe}};
var v{i in {1..nfe}};
var a{i in {1..nfe}};
var phi{i in {1..nfe}};
var w{i in {1..nfe}};

param GX{j in 1..M}=(sum{k in first[j]..last[j]}Obstacle[k,1])/(last[j]-first[j]+1);
param GY{j in 1..M}=(sum{k in first[j]..last[j]}Obstacle[k,2])/(last[j]-first[j]+1);
var stage{i in 1..nfe}=0.7*w[i]^2+0.15*a[i]^2+0.15*(sum{j in 1..M}exp(-0.2*((x[i]-GX[j])^2+(y[i]-GY[j])^2)));
minimize obj: tf+(sum{i in 1..nfe} (if i=1 or i=nfe then 0.5 else 1.0)*hi*stage[i]);
s.t. time_limit_common:
tf <= 100;

s.t. DIFF_dxdt {i in {2..nfe}}:
x[i] = x[i-1] + 0.5*hi * (v[i-1] * cos(theta[i-1]) + v[i] * cos(theta[i]));
s.t. DIFF_dydt {i in {2..nfe}}:
y[i] = y[i-1] + 0.5*hi * (v[i-1] * sin(theta[i-1]) + v[i] * sin(theta[i]));
s.t. DIFF_dthetadt {i in {2..nfe}}:
theta[i] = theta[i-1] + 0.5*hi * (tan(phi[i-1]) * v[i-1] / lw + tan(phi[i]) * v[i] / lw);
s.t. DIFF_dvdt {i in {2..nfe}}:
v[i] = v[i-1] + 0.5*hi * (a[i-1] + a[i]);
s.t. DIFF_dphidt {i in {2..nfe}}:
phi[i] = phi[i-1] + 0.5*hi * (w[i-1] + w[i]);

s.t. Bonds_phi {i in {1..nfe}}:
-phimax <= phi[i] <= phimax;
s.t. Bonds_v {i in {1..nfe}}:
vmin <= v[i] <= vmax;
s.t. Bonds_w {i in {1..nfe}}:
-wmax <= w[i] <= wmax;
s.t. Bonds_a {i in {1..nfe}}:
amin <= a[i] <= amax;

s.t. EQ_init_x :
x[1] = x0;
s.t. EQ_init_y :
y[1] = y0;
s.t. EQ_init_theta :
theta[1] = theta0;
s.t. EQ_init_v :
v[1] = 0;
s.t. EQ_init_phi :
phi[1] = 0;

s.t. EQ_end_x :
x[nfe] = xf;
s.t. EQ_end_y :
y[nfe] = yf;
s.t. EQ_end_theta :
theta[nfe] = thetaf;
s.t. EQ_end_v :
v[nfe] = 0;
s.t. EQ_end_w :
w[nfe] = 0;
s.t. EQ_end_a :
a[nfe] = 0;






var AX{i in {1..nfe}} = x[i] + (lf+lw) * cos(theta[i]) - 0.5*lb * sin(theta[i]);
var AY{i in {1..nfe}} = y[i] + (lf+lw) * sin(theta[i]) + 0.5*lb * cos(theta[i]);
var BX{i in {1..nfe}} = x[i] + (lf+lw) * cos(theta[i]) + 0.5*lb * sin(theta[i]);
var BY{i in {1..nfe}} = y[i] + (lf+lw) * sin(theta[i]) - 0.5*lb * cos(theta[i]);
var CX{i in {1..nfe}} = x[i] - lr * cos(theta[i]) + 0.5*lb * sin(theta[i]);
var CY{i in {1..nfe}} = y[i] - lr * sin(theta[i]) - 0.5*lb * cos(theta[i]);
var DX{i in {1..nfe}} = x[i] - lr * cos(theta[i]) - 0.5*lb * sin(theta[i]);
var DY{i in {1..nfe}} = y[i] - lr * sin(theta[i]) + 0.5*lb * cos(theta[i]);










param body_edge{1..nfe,1..M,1..4,1..3};
param obstacle_edge{1..nfe,1..ngrids,1..3};
var corner_x{idx in 1..nfe,corner in 1..4} = if corner=1 then AX[idx] else if corner=2 then BX[idx] else if corner=3 then CX[idx] else DX[idx];
var corner_y{idx in 1..nfe,corner in 1..4} = if corner=1 then AY[idx] else if corner=2 then BY[idx] else if corner=3 then CY[idx] else DY[idx];
s.t. triangle_corner {idx in 1..nfe,obstacle in 1..M,corner in 1..4}:
body_edge[idx,obstacle,corner,1]*corner_x[idx,corner]+body_edge[idx,obstacle,corner,2]*corner_y[idx,corner]+body_edge[idx,obstacle,corner,3] >= area_epsilon;
s.t. triangle_vertex {idx in 1..nfe,vertex in 1..ngrids}:
obstacle_edge[idx,vertex,1]*((Obstacle[vertex,1]-x[idx])*cos(theta[idx])+(Obstacle[vertex,2]-y[idx])*sin(theta[idx]))
+obstacle_edge[idx,vertex,2]*((Obstacle[vertex,2]-y[idx])*cos(theta[idx])-(Obstacle[vertex,1]-x[idx])*sin(theta[idx]))
+obstacle_edge[idx,vertex,3] >= area_epsilon;

