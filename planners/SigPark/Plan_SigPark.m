function result=Plan_SigPark(c)
% Liu et al. TVT 2024. Equations (1),(18),(24),(31)-(33).
cp.Budget('check');
o=triangle.Config();o.eliminateCorners=true;o.nodes=400;o.areaMargin=.025;
o.k=1500;o.beta1=2;o.beta2=1.2;o.alpha=.9;o.xiScale=.03;o.samples=200000;
o.jerk=.5;o.kappaDot=c.vehicle.wmax/c.vehicle.lw;
result=cp.EmptyResult('SigPark',c.id,'trajectory');
v=c.vehicle;A=min(v.a_accel,v.a_brake);
% Deterministic equal-probability quadrature in xi. The two boundary
% neighborhoods are disjoint, and the shifted exponential is one-sided.
xi=-o.xiScale*log1p(-((1:o.samples)'-.5)/o.samples);
s0=-log((o.k+2*o.beta1)/o.beta2)/o.k;
L=-A;H=0;
for j=1:38
 mid=(L+H)/2;
 if expectation(mid,xi,A,o,s0)>1-o.alpha,L=mid;else,H=mid;end
end
o.low=H;L=0;H=A;
for j=1:38
 mid=(L+H)/2;
 if expectation(mid,xi,A,o,s0)>1-o.alpha,H=mid;else,L=mid;end
end
o.high=L;
assert(o.low<0 && o.high>0 && max(expectation(o.high,xi,A,o,s0),expectation(o.low,xi,A,o,s0))<=1-o.alpha+1e-10);
raw=cp.InitialSearch(c,o.search);
result.diagnostics=struct('search',raw,'options',o);
if ~raw.success,result.status.code='search_failed';result.status.message='Shared initialization failed.';return;end
initial=cp.OptimizationSeed(c,raw,o.nodes);o=cp.ApplyBudget(o);
[q,solver,n]=sg19.Solve(c,initial,o);
if solver.success
 h=q.t(end)/(o.nodes-1);j=diff(q.a)/h;
 rate=q.omega./(v.lw*cos(q.phi).^2);
 worst=max([expectation(min(q.a),xi,A,o,s0),expectation(max(q.a),xi,A,o,s0)]);
 violation=exp(-(A-q.a)/o.xiScale);
 n.jerk=j;n.maxRate=max(abs(rate));n.maxJerk=max(abs(j));
 n.peakActualViolationProbability=max(violation);n.peakApproximateProbability=worst;
 solver.success=n.maxRate<=o.kappaDot+1e-6&&n.maxJerk<=o.jerk+1e-6&&max(abs(q.a([1 end])))<1e-6&&worst<=1-o.alpha+1e-6&&max(violation)<=1-o.alpha+1e-6;
end
result.solver=solver;result.diagnostics.native=n;
if ~isempty(q),result.trajectory=q;end
if solver.success,result.status=struct('success',true,'code','solved','message','Conservative sigmoid chance constraint, jerk and dynamics verified.');
else,result.status.code='optimization_failed';result.status.message=solver.message;end
end
function p=expectation(a,xi,A,o,s0)
s=abs(a+xi)-A;s=s(s>=s0);
p=sum(2*(o.k+o.beta1)./(o.k+o.beta2*exp(-o.k*s))-1)/o.samples;
end
