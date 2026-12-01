function summary = TestGuidanceRules()
% Native mechanism checks. Does not call the common evaluator or dispatcher.
here=fileparts(mfilename('fullpath'));
root=fileparts(fileparts(fileparts(here)));addpath(root);SetupCommonParking();
cfg=BenchmarkConfig();v=cfg.vehicle;o=guidance.Config(v);
c=exampleCase(v);r=guidance.Plan(c);
assert(r.status.success,r.status.message);
assert(all(r.path.gear(1:10)==1)&&r.path.gear(end)==-1);
assert(nnz(diff(r.path.gear)~=0)==1);
assert(max(abs(r.diagnostics.native_endpoint_error))<1e-9);
assert(r.diagnostics.collision_certificate.certified);
assert(max(abs(r.path.phi))<=v.phimax+1e-12);
assert(r.diagnostics.rule.critical_angle<=pi/2);
assert(all(diff(r.path.s)>0)&&max(diff(r.path.s))<=0.05+1e-12);
% Independent RK4 propagation of signed controls verifies terminal calibration.
prior=rng;restore=onCleanup(@()rng(prior));rng(276); %#ok<NASGU>
worst=0;
for j=1:24
    heading=-pi+2*pi*rand; start=[10*rand,10*rand,heading];
    lateral=(0.5+3*rand)*(-1)^j; longitudinal=-2+4*rand;
    goal=[start(1:2)+longitudinal*[cos(heading),sin(heading)]+ ...
        lateral*[-sin(heading),cos(heading)],heading];
    rule=guidance.Calibrate(start,goal,v,o);assert(rule.success);
    q=integrateRK4(start,rule.primitives);
    err=q-goal;err(3)=atan2(sin(err(3)),cos(err(3)));
    worst=max(worst,max(abs(err)));assert(max(abs(err))<1e-8);
end
% Mirror preserves the fixed mechanism, rather than adding a second planner.
mirror=c;mirror.task.y0=-c.task.y0;mirror.task.yf=-c.task.yf;
mirror.obstacle.num_obs=0;mirror.obstacle.obs={};
mr=guidance.Plan(mirror);assert(mr.status.success);
assert(mr.diagnostics.rule.side==-r.diagnostics.rule.side);
assert(abs(mr.path.s(end)-r.path.s(end))<1e-10);
% Nonparallel initial poses, excessive shift and unreachable SP must fail.
bad=c;bad.task.theta0=0.1;b=guidance.Plan(bad);
assert(strcmp(b.status.code,'unsupported_heading')&&isempty(b.path));
bad=c;bad.task.y0=20;b=guidance.Plan(bad);
assert(strcmp(b.status.code,'unsupported_lateral_shift')&&isempty(b.path));
bad=c;bad.task.x0=20;b=guidance.Plan(bad);
assert(strcmp(b.status.code,'unsupported_forward_preparation')&&isempty(b.path));
% A vehicle-body obstruction rejects the sole candidate, with no fallback.
bad=c;bad.obstacle.num_obs=bad.obstacle.num_obs+1;
bad.obstacle.obs{end+1}=rectangle(-1,4,-0.5,0.5);
b=guidance.Plan(bad);assert(strcmp(b.status.code,'rule_collision')&&isempty(b.path));
assert(b.diagnostics.collision_certificate.collision_detected);
paper=guidance.PaperRules(7,35);
assert(abs(paper.x0-8.1)<1e-12&&abs(paper.critical_angle_degrees-48.5)<1e-12);
summary=struct('passed',true,'independent_rk4_connections',24, ...
    'worst_rk4_endpoint_error',worst,'native_example_length',r.path.s(end), ...
    'native_example_clearance_lower_bound',r.diagnostics.collision_certificate.minimum_sample_gap, ...
    'scope','Native RSS adapter and common full-body clearance only; no EvaluateResult call.');
disp(summary);
end

function c=exampleCase(v)
c=struct('id',0,'vehicle',v,'task',struct('x0',-6,'y0',3,'theta0',0, ...
    'xf',0,'yf',0,'thetaf',0),'obstacle',struct('num_obs',3,'obs',{{}}));
c.obstacle.obs={rectangle(-5,-2,-1.3,1.3),rectangle(7,10,-1.3,1.3), ...
    rectangle(-10,15,-3,-1.3)};
end

function ob=rectangle(x1,x2,y1,y2)
ob=struct('x',[x1,x2,x2,x1,x1],'y',[y1,y1,y2,y2,y1]);
end

function q=integrateRK4(q,primitives)
for j=1:size(primitives,1)
    length=abs(primitives(j,1));sgn=sign(primitives(j,1));curv=primitives(j,2);
    n=max(1,ceil(length/0.01));h=length/n;
    f=@(z)sgn*[cos(z(3)),sin(z(3)),curv];
    for k=1:n
        a=f(q);b=f(q+h*a/2);cc=f(q+h*b/2);d=f(q+h*cc);
        q=q+h/6*(a+2*b+2*cc+d);
    end
end
end
