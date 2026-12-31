function result=Plan(c)
cp.Budget('check');
o=hjba.Config();o.seedBase=cp.TrialSeed(o.seedBase+c.id);result=cp.EmptyResult('HJBA',c.id,'path');previous=maxNumCompThreads(1);restore=onCleanup(@()maxNumCompThreads(previous));old=rng;rng(o.seedBase,'twister');restoreRng=onCleanup(@()rng(old)); %#ok<NASGU>
folder=getenv('COMMONPARKING_HJBA_DIR');if isempty(folder),folder=fullfile(tempdir,'CommonParking','hjba',computer('arch'));end;if isfolder(folder),addpath(folder);end
cp.LiveStage('begin','guidance');clock=tic;[samples,guidance]=hjba.Guidance(c,o);preparation=toc(clock);cp.LiveStage('finish','guidance',guidance);result.diagnostics=struct('options',o,'guidance',guidance);
if isempty(samples),result.status.code='empty_guidance';result.status.message='No collision-free numerical BRT node satisfies the paper global-coordinate sampling quadrant.';return;end
count=size(samples,1);branches=cell(count,1);pool=gcp('nocreate');startupAttempts=0;
assert(~isempty(pool)&&pool.NumWorkers<=o.maximumWorkers,'Unexpected pool size.');
workers=min(o.maximumWorkers,pool.NumWorkers);
start=[c.task.x0 c.task.y0 c.task.theta0];
% In capture mode all unfinished branches compete under one stage clock.
% Queueing a branch does not give it a fresh planning stage.
if cp.Budget('full')
 o.branchSeconds=cp.Budget('remaining');reserve=0;
 % Worker processes have separate persistent clocks. Include queueing time.
 o.stageEndMs=double(java.lang.System.currentTimeMillis())+1000*cp.Budget('remaining');
 o.maximumExpanded=Inf;
else
 o.branchSeconds=max(.001,min(o.branchSeconds,cp.Budget('remaining')-.3));reserve=.25;
end
futures=parallel.FevalFuture.empty;
for k=1:count
 futures(k)=parfeval(pool,@hjba.Branch,1,c,samples(k,:),guidance.bounds,o);
end
cancelPending=onCleanup(@()cancel(futures)); %#ok<NASGU>
while true
 waitSeconds=cp.Budget('remaining')-reserve;
 if waitSeconds<=0,break;end
 [index,value]=fetchNext(futures,waitSeconds);
 if isempty(index)||index==0,break;end
 branches{index}=value;
 if isfinite(value.cost)
  best=cp.Incumbent('get');
  if isempty(best)||~isfield(best.solver,'native_cost')||value.cost<best.solver.native_cost
   saved=result;
   saved.path=cp.PathFromArcs(start,value.primitives,c.vehicle,o.outputSpacing);
   if cp.Budget('full')
    err=[saved.path.x(end)-c.task.xf,saved.path.y(end)-c.task.yf,saved.path.theta(end)-c.task.thetaf];
    err(3)=atan2(sin(err(3)),cos(err(3)));
    if max(abs(err))>=1e-6||~laumond.ArcsFree(start,value.primitives,c)
     branches{index}.cost=Inf;
     if all(~cellfun(@isempty,branches)),break;end
     continue
    end
   end
   saved.diagnostics.primitives=value.primitives;
   saved.solver=struct('success',true,'native_cost',value.cost,'best_branch',index);
   saved.status=struct('success',true,'code','native_incumbent','message','Complete connected-state branch retained.');
   cp.Incumbent('set',saved);
  end
  cp.Budget('first');
 end
 if all(~cellfun(@isempty,branches)),break;end
end
completed=find(~cellfun(@isempty,branches));
cancel(futures);
if cp.Budget('full')
 % Each recorded incumbent has already passed the endpoint and arc checks.
 best=cp.Incumbent('get');
 if ~isempty(best),result=best;else,result.status.code='search_budget_exhausted';end
 return
end
for k=1:count
 if isempty(branches{k}),branches{k}=struct('cost',Inf,'primitives',zeros(0,2));end
end
costs=cellfun(@(a)a.cost,branches);[cost,best]=min(costs);result.solver=struct('success',isfinite(cost),'connected_states',count,'completed_branches',numel(completed),'uncollected_branches',count-numel(completed),'successful_branches',nnz(isfinite(costs)),'branch_costs',costs,'workers',workers,'pool_startup_attempts',startupAttempts,'guidance_time_s',preparation,'best_branch',best);
result.diagnostics.completed_indices=completed;
result.diagnostics.branches=branches;
if ~isfinite(cost),result.status.code='search_budget_exhausted';result.status.message='All connected-state branches failed within their disclosed finite search budgets.';return;end
result.solver.native_cost=cost;
p=branches{best}.primitives;result.path=cp.PathFromArcs(start,p,c.vehicle,o.outputSpacing);result.diagnostics.primitives=p;
endpoint=[result.path.x(end)-c.task.xf,result.path.y(end)-c.task.yf,atan2(sin(result.path.theta(end)-c.task.thetaf),cos(result.path.theta(end)-c.task.thetaf))];
assert(max(abs(endpoint))<1e-6&&laumond.ArcsFree(start,p,c));
result.status=struct('success',true,'code','path_found','message','Numerical HJ guidance and connected-state bidirectional search returned the shortest successful branch; continuous full-body arc checks passed.');
end
