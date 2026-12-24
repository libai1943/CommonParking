# Three-stage simultaneous collocation on equal time samples. Polygon avoidance via the CommonParking area branches.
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

minimize obj:
tf;
s.t. time_limit_common:
tf <= 100;

param gamma;param krate;var jerk{2..nfe} >= -gamma, <= gamma;
s.t. colloc_x_1 {i in 2..nfe by 3}: (-2)*x[i-1+0] + (-3)*x[i-1+1] + (6)*x[i-1+2] + (-1)*x[i-1+3]=6*hi*(v[i]*cos(theta[i]));
s.t. colloc_y_1 {i in 2..nfe by 3}: (-2)*y[i-1+0] + (-3)*y[i-1+1] + (6)*y[i-1+2] + (-1)*y[i-1+3]=6*hi*(v[i]*sin(theta[i]));
s.t. colloc_theta_1 {i in 2..nfe by 3}: (-2)*theta[i-1+0] + (-3)*theta[i-1+1] + (6)*theta[i-1+2] + (-1)*theta[i-1+3]=6*hi*(v[i]*tan(phi[i])/lw);
s.t. colloc_v_1 {i in 2..nfe by 3}: (-2)*v[i-1+0] + (-3)*v[i-1+1] + (6)*v[i-1+2] + (-1)*v[i-1+3]=6*hi*(a[i]);
s.t. colloc_phi_1 {i in 2..nfe by 3}: (-2)*phi[i-1+0] + (-3)*phi[i-1+1] + (6)*phi[i-1+2] + (-1)*phi[i-1+3]=6*hi*(w[i]);
s.t. colloc_a_1 {i in 2..nfe by 3}: (-2)*a[i-1+0] + (-3)*a[i-1+1] + (6)*a[i-1+2] + (-1)*a[i-1+3]=6*hi*(jerk[i]);
s.t. colloc_x_2 {i in 3..nfe by 3}: (1)*x[i-2+0] + (-6)*x[i-2+1] + (3)*x[i-2+2] + (2)*x[i-2+3]=6*hi*(v[i]*cos(theta[i]));
s.t. colloc_y_2 {i in 3..nfe by 3}: (1)*y[i-2+0] + (-6)*y[i-2+1] + (3)*y[i-2+2] + (2)*y[i-2+3]=6*hi*(v[i]*sin(theta[i]));
s.t. colloc_theta_2 {i in 3..nfe by 3}: (1)*theta[i-2+0] + (-6)*theta[i-2+1] + (3)*theta[i-2+2] + (2)*theta[i-2+3]=6*hi*(v[i]*tan(phi[i])/lw);
s.t. colloc_v_2 {i in 3..nfe by 3}: (1)*v[i-2+0] + (-6)*v[i-2+1] + (3)*v[i-2+2] + (2)*v[i-2+3]=6*hi*(a[i]);
s.t. colloc_phi_2 {i in 3..nfe by 3}: (1)*phi[i-2+0] + (-6)*phi[i-2+1] + (3)*phi[i-2+2] + (2)*phi[i-2+3]=6*hi*(w[i]);
s.t. colloc_a_2 {i in 3..nfe by 3}: (1)*a[i-2+0] + (-6)*a[i-2+1] + (3)*a[i-2+2] + (2)*a[i-2+3]=6*hi*(jerk[i]);
s.t. colloc_x_3 {i in 4..nfe by 3}: (-2)*x[i-3+0] + (9)*x[i-3+1] + (-18)*x[i-3+2] + (11)*x[i-3+3]=6*hi*(v[i]*cos(theta[i]));
s.t. colloc_y_3 {i in 4..nfe by 3}: (-2)*y[i-3+0] + (9)*y[i-3+1] + (-18)*y[i-3+2] + (11)*y[i-3+3]=6*hi*(v[i]*sin(theta[i]));
s.t. colloc_theta_3 {i in 4..nfe by 3}: (-2)*theta[i-3+0] + (9)*theta[i-3+1] + (-18)*theta[i-3+2] + (11)*theta[i-3+3]=6*hi*(v[i]*tan(phi[i])/lw);
s.t. colloc_v_3 {i in 4..nfe by 3}: (-2)*v[i-3+0] + (9)*v[i-3+1] + (-18)*v[i-3+2] + (11)*v[i-3+3]=6*hi*(a[i]);
s.t. colloc_phi_3 {i in 4..nfe by 3}: (-2)*phi[i-3+0] + (9)*phi[i-3+1] + (-18)*phi[i-3+2] + (11)*phi[i-3+3]=6*hi*(w[i]);
s.t. colloc_a_3 {i in 4..nfe by 3}: (-2)*a[i-3+0] + (9)*a[i-3+1] + (-18)*a[i-3+2] + (11)*a[i-3+3]=6*hi*(jerk[i]);
s.t. kdot{i in 2..nfe}: -krate <= w[i]/(lw*cos(phi[i])^2) <= krate;
s.t. a_init: a[1]=0;
s.t. w_ini:w[1]=0;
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


# Degree-two Bernstein bounds for the cubic derivatives over each finite element.
s.t. bernstein_phi0_upper {i in 1..nfe-3 by 3}: ((-11)*phi[i+0] + (18)*phi[i+1] + (-9)*phi[i+2] + (2)*phi[i+3])/6 <= wmax*hi;
s.t. bernstein_phi0_lower {i in 1..nfe-3 by 3}: ((-11)*phi[i+0] + (18)*phi[i+1] + (-9)*phi[i+2] + (2)*phi[i+3])/6 >= -wmax*hi;
s.t. bernstein_phi1_upper {i in 1..nfe-3 by 3}: ((7)*phi[i+0] + (-27)*phi[i+1] + (27)*phi[i+2] + (-7)*phi[i+3])/6 <= wmax*hi;
s.t. bernstein_phi1_lower {i in 1..nfe-3 by 3}: ((7)*phi[i+0] + (-27)*phi[i+1] + (27)*phi[i+2] + (-7)*phi[i+3])/6 >= -wmax*hi;
s.t. bernstein_v0_upper {i in 1..nfe-3 by 3}: ((-11)*v[i+0] + (18)*v[i+1] + (-9)*v[i+2] + (2)*v[i+3])/6 <= amax*hi;
s.t. bernstein_v0_lower {i in 1..nfe-3 by 3}: ((-11)*v[i+0] + (18)*v[i+1] + (-9)*v[i+2] + (2)*v[i+3])/6 >= amin*hi;
s.t. bernstein_v1_upper {i in 1..nfe-3 by 3}: ((7)*v[i+0] + (-27)*v[i+1] + (27)*v[i+2] + (-7)*v[i+3])/6 <= amax*hi;
s.t. bernstein_v1_lower {i in 1..nfe-3 by 3}: ((7)*v[i+0] + (-27)*v[i+1] + (27)*v[i+2] + (-7)*v[i+3])/6 >= amin*hi;
