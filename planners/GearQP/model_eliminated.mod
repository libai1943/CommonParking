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

# Objective below

s.t. time_limit_common:
tf <= 100;

s.t. DIFF_dxdt {i in {2..nfe}}:
x[i] = x[i-1] + hi * v[i-1] * cos(theta[i-1]);
s.t. DIFF_dydt {i in {2..nfe}}:
y[i] = y[i-1] + hi * v[i-1] * sin(theta[i-1]);
s.t. DIFF_dthetadt {i in {2..nfe}}:
theta[i] = theta[i-1] + hi * tan(phi[i-1]) * v[i-1] / lw;
s.t. DIFF_dvdt {i in {2..nfe}}:
v[i] = v[i-1] + hi * a[i-1];
s.t. DIFF_dphidt {i in {2..nfe}}:
phi[i] = phi[i-1] + hi * w[i-1];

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











param nr integer;
param cut{1..nr+1} integer;
param direction{1..nr};
param minrun;param preferred;param jerk;param friction;
param b1{1..4*nfe};param b2{1..4*nfe};param b3{1..4*nfe};param b4{1..4*nfe};
var corner_x{i in 1..nfe,j in 1..4} = if j=1 then AX[i] else if j=2 then BX[i] else if j=3 then CX[i] else DX[i];
var corner_y{i in 1..nfe,j in 1..4} = if j=1 then AY[i] else if j=2 then BY[i] else if j=3 then CY[i] else DY[i];
s.t. xminmax{i in 1..nfe,j in 1..4}: b1[(j-1)*nfe+i] <= corner_x[i,j] <= b2[(j-1)*nfe+i];
s.t. yminmax{i in 1..nfe,j in 1..4}: b3[(j-1)*nfe+i] <= corner_y[i,j] <= b4[(j-1)*nfe+i];
s.t. initial_a:a[1]=0;
s.t. initial_w:w[1]=0;
s.t. initial_j:a[2]=a[1];
s.t. final_j:a[nfe-1]=a[nfe];
s.t. jerk_limit{i in 1..nfe-1}: -jerk <= (a[i+1]-a[i])/hi <= jerk;
s.t. roll{i in 1..nfe}: -9.8*friction <= v[i]^2*tan(phi[i])/lw <= 9.8*friction;
s.t. signs{j in 1..nr,i in cut[j]+1..cut[j+1]-1}: direction[j]*v[i]>=0;
s.t. stopped{j in 2..nr}:v[cut[j]]=0;
var dist{j in 1..nr}=direction[j]*hi*(sum{i in cut[j]..cut[j+1]-1}v[i]);
s.t. minseg{j in 1..nr}:dist[j]>=minrun;
var delta{j in 1..nr}=dist[j]-preferred;
minimize objective:tf+0.05*(sum{i in 1..nfe}(a[i]^2+phi[i]^2+w[i]^2))+
 (sum{j in 1..nr:direction[j]<0}(delta[j]/(1+exp(-delta[j]))+0.278464542761074)^2);
