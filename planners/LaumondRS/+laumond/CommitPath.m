function saved=CommitPath(c,result,start,primitives,info)
% Publish the path and its cost in one step. A check interrupted by the
% deadline cannot replace a previously verified candidate.
cfg=BenchmarkConfig();saved=result;
saved.path=cp.PathFromArcs(start,primitives,c.vehicle,cfg.output.path_spacing_max_m);
x=saved.path;
err=[x.x(end)-c.task.xf,x.y(end)-c.task.yf,x.theta(end)-c.task.thetaf];
err(3)=atan2(sin(err(3)),cos(err(3)));
assert(max(abs(err))<1e-6&&laumond.ArcsFree(start,x.geometry.primitives,c),'The path failed geometric validation.');
saved.status=struct('success',true,'code','native_incumbent','message','Verified Reeds-Shepp path retained.');
saved.solver.success=true;saved.solver.native_cost=x.s(end);
if nargin<5
 info=struct('initial_length',x.s(end),'final_length',x.s(end),'attempts',0,'accepted_shortcuts',0,'time_s',0);
end
saved.solver.shortening=info;
saved.diagnostics.primitives=primitives;
cp.Budget('check');
cp.Incumbent('set',saved);
cp.Budget('first');
end
