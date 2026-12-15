function r=FromNative(n,c,o)
r=cp.EmptyResult('HOPE',c.id,'path');clock=tic;
r.status=struct('success',n.success,'code',['hope_' lower(n.status)],'message','Author SAC/RS policy with the common terminal threshold.');
if n.success&&~isempty(n.primitives)
 r.path=cp.PathFromArcs([c.task.x0 c.task.y0 c.task.theta0],n.primitives,c.vehicle,.05);
end
if ~isempty(r.path),r.path.reference_mode=o.referenceMode;end
r.computation_time_s=n.seconds+toc(clock);r.diagnostics=n;
if r.computation_time_s>100,r.status.success=false;r.status.code='planning_deadline_exceeded';end
end
