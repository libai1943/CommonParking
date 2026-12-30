function TestBetaParkSpacing()
% From the repository root, run addpath('tests'); TestBetaParkSpacing
% Test the spline stage directly. Ordinary search uses a smaller curvature.
SetupCommonParking();
cfg=BenchmarkConfig();
c=struct('id',1,'vehicle',cfg.vehicle, ...
    'task',struct('x0',0,'y0',0,'theta0',0), ...
    'obstacle',struct('num_obs',0));
k=c.vehicle.kappa_max;

first=betapark.FitArcChain(c,[0.4 k]);
checkEmptyRun(first,1,0.4,k);

second=betapark.FitArcChain(c,[0.6 0;-0.4 -k]);
checkEmptyRun(second,2,0.4,k);
assert(second.diagnostics.runs{1}.bodyFree && second.diagnostics.runs{1}.spacing>0);

% Each straight run has 60 equal intervals, a stop at each end and a
% triangular speed profile with a peak at its midpoint.
good=betapark.FitArcChain(c,[0.6 0;-0.6 0]);
assert(good.status.success && strcmp(good.status.code,'spline_generated'));
q=good.trajectory;
assert(numel(q.t)==121 && all(diff(q.t)>0));
assert(max(abs(q.x([1 61 121])-[0;0.6;0]))<1e-10);
assert(max(abs([q.y;q.theta;q.phi;q.v([1 61 121])]))<1e-10);
assert(all(q.v(2:60)>0) && all(q.v(62:120)<0));
assert(abs(q.t(end)-4*sqrt(0.6/c.vehicle.a_accel))<1e-9);
end

function checkEmptyRun(result,index,len,rho)
assert(~result.status.success && isempty(result.trajectory));
assert(strcmp(result.status.code,'spline_spacing_exhausted'));
d=result.diagnostics.runs{index};
assert(d.run==index && d.length==len && d.cap==0 && d.rho==rho && d.attempts==0);
assert(~any(isfield(d,{'maxphi','bodyFree','spacing'})));
assert(strcmp(result.status.message,jsonencode(d)));
end
