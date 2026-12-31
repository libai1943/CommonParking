function saved=CommitPath(c,result,pp,info,check)
% Publish a complete path and its diagnostics together, after verification.
% A deadline during construction or verification leaves the previous path intact.
if nargin<5,check=@()cp.Budget('check');end
check();
assert(strcmp(result.planner,'WGRRT') && result.case_id==c.id);
start=[c.task.x0 c.task.y0 c.task.theta0];
saved=result;
saved.path=cp.PathFromArcs(start,pp,c.vehicle,result.diagnostics.options.outputSpacing);
% Verify the exported primitives, including both sides of any new shortcut.
assert(wgrrt.ArcsFree(start,saved.path.geometry.primitives,c), ...
    'WGRRT:InvalidSweep','Exact swept-body verification failed.');
check();
err=[saved.path.x(end)-c.task.xf,saved.path.y(end)-c.task.yf,saved.path.theta(end)-c.task.thetaf];
err(3)=atan2(sin(err(3)),cos(err(3)));
assert(max(abs(err))<1e-6,'WGRRT:InvalidEndpoint','The composed graph path misses the goal.');
if nargin<4 || isempty(info)
    distance=sum(abs(pp(:,1)));
    info=struct('initial_length',distance,'final_length',distance,'attempts',0, ...
        'accepted_shortcuts',0,'consecutive_failures',0,'time_s',0);
    saved.diagnostics.unshortened_primitives=pp;
end
saved.solver.native_cost=sum(abs(saved.path.geometry.primitives(:,1)));
saved.solver.shortening=info;
saved.solver.success=true;
saved.diagnostics.primitives=pp;
saved.status=struct('success',true,'code','native_incumbent', ...
    'message','Complete WGRRT path verified for swept-body clearance and endpoint accuracy.');
check();
cp.Incumbent('set',saved);
cp.Budget('first');
end
