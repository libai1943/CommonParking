function result=Plan(c)
cp.Budget('check');
o=teb.Config();o.vehicle=c.vehicle;env=teb.Prepare(c);result=cp.EmptyResult('TEB',c.id,'trajectory');
state=rng;previous=maxNumCompThreads(1);cleanupRng=onCleanup(@()rng(state));cleanupThreads=onCleanup(@()maxNumCompThreads(previous));rng(cp.TrialSeed(o.seedBase+c.id),'twister'); %#ok<NASGU>
raw=cp.InitialSearch(c,o.search);result.diagnostics=struct('options',o,'search',raw,'cycles',{{}});
candidates=struct('pose',{},'dt',{},'cost',{},'signature',{},'origin',{},'solver',{});
if raw.success
 p=cp.PathFromArcs([c.task.x0 c.task.y0 c.task.theta0],raw.primitives,c.vehicle,o.spacing);
 b=teb.Initialize([p.x p.y p.theta],o,'global_hybrid_astar');
 if isfield(o,'stoppedSeed')&&o.stoppedSeed
  % Initialize the elastic band from the unmodified search arcs. No CG
  % iterations are used. Build rate-limited poses and controls together.
  bp=hacg.ContinuousPath(c,raw);
  q=hacg.Profile(bp,c.vehicle,o.constraintNodes,false);b.pose=[q.x q.y q.theta q.v q.phi];b.dt=diff(q.t);
 end
 b.signature=teb.Signature(b.pose(:,1:2),env);candidates=b;
end
timer=tic;cycle=0;extended=cp.Budget('active')&&cp.Budget('full');
notify=[];if extended,notify=@retain;end
% The time study repeats the planner's existing randomized topology cycles.
% The ordinary benchmark keeps its prescribed number of cycles.
while extended||cycle<o.planningCycles
 if cp.Budget('remaining')<=cp.Budget('reserve'),break;end
 cycle=cycle+1;
 candidates=teb.Maintain(candidates,c,env,o);[candidates,exploration]=teb.Explore(candidates,c,env,o);
 entry=struct('exploration',exploration,'stages',{{}});keep=true(size(candidates));
 for k=1:numel(candidates)
  if cp.Budget('remaining')<cp.Budget('reserve'),break;end
  b=candidates(k);
  for resize=1:o.resizeCalls
   if (~extended&&toc(timer)>o.maxSeconds)||cp.Budget('remaining')<=cp.Budget('reserve'),break;end
   b=teb.Resize(b,o);[b,info]=teb.Optimize(b,env,o,notify);entry.stages{k,resize}=info;
   if ~info.success,keep(k)=false;break;end
   if extended&&info.converged,retain(b);end
  end
  candidates(k)=b;
  if ~extended&&b.solver.success&&isfinite(b.cost),retain(b);end
 end
 candidates=candidates(keep);result.diagnostics.cycles{cycle}=entry;
end
if extended
 savedBest=cp.Incumbent('get');
 if ~isempty(savedBest)
  savedBest.diagnostics.cycles=result.diagnostics.cycles;
  result=savedBest;
 else
  result.status.code='no_optimized_candidate';result.status.message='No optimized band passed its native limits.';
 end
 return
end
% A deadline may interrupt the candidate loop. Never select an untouched seed
% on the strength of LM progress made by a different topology.
evaluated=arrayfun(@(b)b.solver.success&&isfinite(b.cost)&& ...
 (b.solver.converged||b.solver.total_accepted_steps>0),candidates);
candidates=candidates(evaluated);
if isempty(candidates),result.status.code='no_optimized_candidate';result.status.message='Topology exploration/LM produced no valid finite candidate.';return;end
valid=arrayfun(@limitsPassed,candidates);costs=[candidates.cost];if any(valid),costs(~valid)=Inf;end;[~,index]=min(costs);best=candidates(index);[q,export]=teb.Export(best,env,o);
result.diagnostics.candidates=candidates;result.diagnostics.selected=index;result.diagnostics.export=export;
[~,parts]=teb.Residual(teb.Pack(best),best,env,o);result.diagnostics.penalties=parts;
result.solver=struct('success',export.success,'code','fixed_budget_lm','selected_cost',best.cost,'native_cost',best.cost, ...
 'cycles',numel(result.diagnostics.cycles),'candidates',numel(candidates),'selected_origin',best.origin,'convergence_certificate',best.solver.converged,'accepted_lm_steps',best.solver.total_accepted_steps);
if ~export.success,result.status.code=export.code;return;end
result.trajectory=q;result.status=struct('success',true,'code','finite_budget_completed', ...
 'message','Topology exploration and the fixed-budget soft-constraint LM completed; feasibility is assessed separately.');
 function valid=limitsPassed(b)
  valid=max(abs(b.pose(:,4)))<=c.vehicle.vmax+1e-3&&max(abs(b.pose(:,5)))<=c.vehicle.phimax+1e-3&&max(abs(diff(b.pose(:,4))./b.dt))<=c.vehicle.amax+1e-3&&max(abs(diff(b.pose(:,5))./b.dt))<=c.vehicle.wmax+1e-3;
 end
 function retain(band)
  current=cp.Incumbent('get');
  if ~isempty(current)&&band.cost>=current.solver.selected_cost,return;end
  if ~limitsPassed(band),return;end
  [trajectory,ex]=teb.Export(band,env,o);
  if ~ex.success,return;end
  saved=result;
  if extended,saved.diagnostics.cycles={};end
  saved.trajectory=trajectory;
  saved.solver=struct('success',true,'selected_cost',band.cost,'native_cost',band.cost, ...
     'cycles',cycle,'selected_origin',band.origin,'accepted_lm_steps',band.solver.total_accepted_steps, ...
     'convergence_certificate',band.solver.converged);
  saved.status=struct('success',true,'code','native_incumbent','message','Native optimized TEB band retained.');
  cp.Incumbent('set',saved);cp.Budget('first');
 end

end
