function TestWGRRTDeadline(nativeDir)
% Run at repository root after addpath('tests'). No clock races or sleeps.
% Optionally pass the native MAT directory for a full 12-by-30 path audit.
SetupCommonParking();
cp.Budget('stop');cp.Incumbent('clear');
prior=rng;cleanup=onCleanup(@()restore(prior)); %#ok<NASGU>
c=cp.PlanningCase(LoadCase(5));
start=[c.task.x0 c.task.y0 c.task.theta0];
o=wgrrt.Config();o.shortcutIterations=1;
connection=reedsSheppConnection('MinTurningRadius',1/c.vehicle.kappa_max, ...
    'ForwardCost',1,'ReverseCost',1);
base=cp.EmptyResult('WGRRT',c.id,'path');
base.diagnostics.options=o;
% A legal case-5 chain with an extra out-and-back on its straight segment.
% The seeded shortcut spans this detour. The planner never loads this fixture.
k=c.vehicle.kappa_max;
A=[.0378826103462154 k;.9856792785511571 k;-.10124014676543647 -k; ...
    .2929790845731426 k;-1.2984981444284283 -k;-1.605512817725481 -k; ...
    -4.377546980820696 0;4.377546980820696 0;-4.377546980820696 0; ...
    -1.4521673899352863 k;-.3747827022969261 k];
first=wgrrt.CommitPath(c,base,A);
assert(isequaln(first,cp.Incumbent('get')));
rng(6,'twister');
[B,info]=wgrrt.Shorten(start,A,c,o,connection,first);
best=cp.Incumbent('get');
assert(info.accepted_shortcuts==1 && info.initial_length>info.final_length);
assert(isequal(best.diagnostics.primitives,B));
assert(best.solver.shortening.accepted_shortcuts==1);
assert(abs(best.solver.shortening.final_length-best.path.s(end))<1e-10);
assert(wgrrt.ArcsFree(start,best.path.geometry.primitives,c));
err=[best.path.x(end)-c.task.xf,best.path.y(end)-c.task.yf,best.path.theta(end)-c.task.thetaf];
err(3)=atan2(sin(err(3)),cos(err(3)));
assert(max(abs(err))<1e-6);

% Interrupt the next operation immediately after accepting B.
cp.Budget('start',0);
expect(@()wgrrt.ArcsFree(start,A,c),'CommonParking:BudgetExceeded',best);
cp.Budget('stop');

% Interrupt the final check. B, not A, must survive.
count=0;limit=2;
expect(@()wgrrt.CommitPath(c,first,B,info,@checkpoint),'CommonParking:BudgetExceeded',best);

% Interrupt B before the sweep, after the sweep and just before publication.
first=wgrrt.CommitPath(c,base,A);
for step=1:3
    limit=step;count=0;
    expect(@()wgrrt.CommitPath(c,first,B,info,@checkpoint),'CommonParking:BudgetExceeded',first);
end
% Invalid endpoints and an obstructed return trip cannot replace A either.
short=B;short(end,1)=short(end,1)+1e-4;
expect(@()wgrrt.CommitPath(c,first,short,info),'WGRRT:InvalidEndpoint',first);
expect(@()wgrrt.CommitPath(c,first,[-4 0;4 0;B],info),'WGRRT:InvalidSweep',first);

% A fresh trial without a verified path must have no fallback.
cp.Incumbent('clear');
count=0;limit=3;
expect(@()wgrrt.CommitPath(c,base,A,[],@checkpoint),'CommonParking:BudgetExceeded',[]);
disp('WGRRT validated-incumbent checks passed.');
if nargin>0
    verifyTrials(nativeDir);
end
    function checkpoint()
        count=count+1;
        if count==limit
            error('CommonParking:BudgetExceeded','Injected deadline.');
        end
    end
end

function verifyTrials(nativeDir)
checked=0;fallbacks=0;shortenedFallbacks=0;
for caseId=1:12
    c=cp.PlanningCase(LoadCase(caseId));
    start=[c.task.x0 c.task.y0 c.task.theta0];
    for trial=1:30
        file=fullfile(nativeDir,sprintf('WGRRT_%02d_%02d.mat',caseId,trial));
        data=load(file,'result');r=data.result;
        assert(strcmp(r.planner,'WGRRT') && r.case_id==caseId);
        assert(r.trial_seed==261210000+caseId*100+trial);
        assert(~strcmp(r.status.code,'planner_exception'));
        if ~r.status.success,continue;end
        d=r.diagnostics;s=r.solver.shortening;
        assert(r.solver.success && s.accepted_shortcuts<=s.attempts);
        assert(abs(s.initial_length-sum(abs(d.unshortened_primitives(:,1))))<1e-8);
        assert(abs(s.final_length-sum(abs(d.primitives(:,1))))<1e-8);
        assert(s.final_length<=s.initial_length+1e-8);
        assert((s.accepted_shortcuts>0)==(s.initial_length-s.final_length>1e-8));
        p=cp.PathFromArcs(start,d.primitives,c.vehicle,d.options.outputSpacing);
        assert(isequaln(p.geometry,r.path.geometry) && isequal(size(p.s),size(r.path.s)));
        assert(max(abs([p.s-r.path.s,p.x-r.path.x,p.y-r.path.y,p.theta-r.path.theta]),[],'all')<1e-9);
        assert(wgrrt.ArcsFree(start,r.path.geometry.primitives,c));
        err=[r.path.x(end)-c.task.xf,r.path.y(end)-c.task.yf,r.path.theta(end)-c.task.thetaf];
        err(3)=atan2(sin(err(3)),cos(err(3)));
        assert(max(abs(err))<1e-6);
        checked=checked+1;
        if strcmp(r.status.code,'native_incumbent')
            assert(d.refinement_stopped_at_deadline);
            fallbacks=fallbacks+1;
            shortenedFallbacks=shortenedFallbacks+(s.accepted_shortcuts>0);
        else
            assert(strcmp(r.status.code,'path_found'));
        end
    end
end
assert(checked>0);
fprintf('WGRRT 360 runs, %d paths verified, %d deadline returns, %d shortened deadline returns.\n', ...
    checked,fallbacks,shortenedFallbacks);
end

function expect(action,identifier,saved)
try
    action();
catch problem
    if ~strcmp(problem.identifier,identifier),rethrow(problem);end
    assert(isequaln(cp.Incumbent('get'),saved));
    return
end
error('TestWGRRTDeadline:NoInterruption','Expected %s.',identifier);
end

function restore(prior)
cp.Budget('stop');cp.Incumbent('clear');rng(prior);
end
