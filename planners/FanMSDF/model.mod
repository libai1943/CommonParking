# Fan et al., IEEE TSMC:S (2024). Equation (8) MSDF gates in both directions.
# Only the time/RK4/bicycle interface is shared with the CommonParking adapter.
param N integer >=2;param bx{1..4};param body_y{1..4};param boundary{1..6};
param lw;param vmax;param amax;param phimax;param wmax;
param min_time;param max_time;param time_weight;param acceleration_weight;param steer_weight;
param band;param turn;param margin;param x0{0..N};param y0{0..N};param th0{0..N};
param U integer>=0;param W integer>=0;
set I:=1..U;set J:=1..W;
param t1{I} integer;param k1{I} integer;param tx1{I};param ty1{I};
param nx1{I};param ny1{I};param lo1{I};param hi1{I};param b1{I};
param t2{J} integer;param k2{J} integer;param l2{J} integer;
param tx2{J};param ty2{J};param nx2{J};param ny2{J};param b2{J};
param ox2{J};param oy2{J};param so2{J};
var tf >=min_time,<=max_time;var h=tf/N;
var x{i in 0..N} >= x0[i]-band,<=x0[i]+band;var y{i in 0..N}>=y0[i]-band,<=y0[i]+band;var theta{i in 0..N}>=th0[i]-turn,<=th0[i]+turn;var v{0..N}>=-vmax,<=vmax;var phi{0..N}>=-phimax,<=phimax;
var a{0..N-1}>=-amax,<=amax;var omega{0..N-1}>=-wmax,<=wmax;
var vm{i in 0..N-1}=v[i]+h/2*a[i];var ve{i in 0..N-1}=v[i]+h*a[i];
var pm{i in 0..N-1}=phi[i]+h/2*omega[i];var pe{i in 0..N-1}=phi[i]+h*omega[i];
var th2{i in 0..N-1}=theta[i]+h/2*v[i]*tan(phi[i])/lw;
var th3{i in 0..N-1}=theta[i]+h/2*vm[i]*tan(pm[i])/lw;
var th4{i in 0..N-1}=theta[i]+h*vm[i]*tan(pm[i])/lw;
minimize cost:h*sum{i in 0..N-1}(time_weight+acceleration_weight*a[i]^2+steer_weight*phi[i]^2);
subject to x_flow{i in 0..N-1}:x[i+1]=x[i]+h/6*(v[i]*cos(theta[i])+2*vm[i]*cos(th2[i])+2*vm[i]*cos(th3[i])+ve[i]*cos(th4[i]));
subject to y_flow{i in 0..N-1}:y[i+1]=y[i]+h/6*(v[i]*sin(theta[i])+2*vm[i]*sin(th2[i])+2*vm[i]*sin(th3[i])+ve[i]*sin(th4[i]));
subject to theta_flow{i in 0..N-1}:theta[i+1]=theta[i]+h/(6*lw)*(v[i]*tan(phi[i])+4*vm[i]*tan(pm[i])+ve[i]*tan(pe[i]));
subject to velocity_flow{i in 0..N-1}:v[i+1]=ve[i];
subject to steering_flow{i in 0..N-1}:phi[i+1]=pe[i];
subject to start_x:x[0]=boundary[1];subject to start_y:y[0]=boundary[2];
subject to start_theta:theta[0]=boundary[3];
subject to start_v:v[0]=0;subject to start_phi:phi[0]=0;
subject to goal_x:x[N]=boundary[4];subject to goal_y:y[N]=boundary[5];
subject to goal_theta:theta[N]=boundary[6];
subject to goal_v:v[N]=0;
var px{i in 0..N,j in 1..4}=x[i]+cos(theta[i])*bx[j]-sin(theta[i])*body_y[j];
var py{i in 0..N,j in 1..4}=y[i]+sin(theta[i])*bx[j]+cos(theta[i])*body_y[j];

# Equation (8) D(a,b) = a-b + abs(a-b). Evaluate each product
# D(p,0)*D(q,0)*g>=0 as max(g,-p,-q)>=0, max(a,b)=b+D(a,b)/2.
# This is sign-equivalent, including the zero end points. Avoids
# multiplying an active gap by a near-zero projection length in metres.
# Check.m independently verifies the two original products after solving.
# Body vertex/obstacle edge (13). Obstacle vertices in CCW order.
var s1{i in I}=px[t1[i],k1[i]]*tx1[i]+py[t1[i],k1[i]]*ty1[i];
var gap1{i in I}=px[t1[i],k1[i]]*nx1[i]+py[t1[i],k1[i]]*ny1[i]-b1[i]-margin;
var Uoff{i in I}=(lo1[i]-hi1[i]+abs(lo1[i]+hi1[i]-2*s1[i]))/2;
subject to BtoO{i in I}:(gap1[i]+Uoff[i]+abs(gap1[i]-Uoff[i]))/2>=0;
# Obstacle vertex/body edge. Reverse the roles in (13) for the implicit test (7a).
# Facing edges of a CCW upper outline have decreasing tangential coordinate.
var s2a{i in J}=px[t2[i],k2[i]]*tx2[i]+py[t2[i],k2[i]]*ty2[i]-so2[i];
var s2b{i in J}=so2[i]-px[t2[i],l2[i]]*tx2[i]-py[t2[i],l2[i]]*ty2[i];
var gap2{i in J}=(ox2[i]-x[t2[i]])*(nx2[i]*cos(theta[t2[i]])-ny2[i]*sin(theta[t2[i]]))+
 (oy2[i]-y[t2[i]])*(nx2[i]*sin(theta[t2[i]])+ny2[i]*cos(theta[t2[i]]))-b2[i]-margin;
var Woff{i in J}=(-s2a[i]-s2b[i]+abs(s2a[i]-s2b[i]))/2;
subject to OtoB{i in J}:(gap2[i]+Woff[i]+abs(gap2[i]-Woff[i]))/2>=0;
