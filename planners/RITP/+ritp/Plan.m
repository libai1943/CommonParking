function result=Plan(c)
cp.Budget('check');
o=ritp.Config();result=cp.EmptyResult('RITP',c.id,'trajectory');
previous=maxNumCompThreads(1);restore=onCleanup(@()maxNumCompThreads(previous)); %#ok<NASGU>
result.diagnostics=struct('options',o);seedCase=c;
seedCase.vehicle.kappa_max=o.searchCurvatureFraction*c.vehicle.kappa_max;
seedCase.vehicle.turning_radius_min=1/seedCase.vehicle.kappa_max;
seedCase.vehicle.phimax=atan(seedCase.vehicle.kappa_max*c.vehicle.lw);
raw=cp.InitialSearch(seedCase,o.search);result.diagnostics.search=raw;
if ~raw.success,result.status.code='initialization_failed';result.status.message='Hybrid A* did not find the reference path.';return;end
t=c.task;p=cp.PathFromArcs([t.x0 t.y0 t.theta0],raw.primitives,c.vehicle,o.referenceSpacing);
result.diagnostics.initial_path=p;cuts=p.cusp_indices;count=numel(cuts)-1;phases=cell(count,1);q=[];
references=cell(count,1);gears=zeros(count,1);
for k=1:count,rows=cuts(k):cuts(k+1);references{k}=[p.x(rows) p.y(rows) p.theta(rows)];gears(k)=p.gear(rows(1));end
referenceClock=cp.ReferenceClock(diff(p.s(cuts)),gears,c.vehicle,o.constraintNodes,3);
nodeCounts=referenceClock.counts;
% Small parking phases avoid process-pool startup in the serial adapter.
active=cell(count,1);redo=true(count,1);starts=zeros(count,1);
for pass=1:o.maximumIterations
q=[];
for k=find(redo(:))'
 local=o;local.phaseNodes=nodeCounts(k);local.activeTimes=active{k};
 phases{k}=ritp.Phase(references{k},gears(k),c,local);
end
result.diagnostics.phases=phases;
for k=1:count
 phase=phases{k};
 if ~phase.success,result.solver=phase.solver;result.solver.success=false;result.status.code=phase.code;result.status.message='A phase failed its QP, collision or physical steering check.';return;end
 q=ritp.Join(q,phase.trajectory,c.vehicle.wmax);
 starts(k)=q.t(end)-phase.duration;
end
q=ritp.Join(q,[],c.vehicle.wmax);
durations=cellfun(@(phase)phase.duration,phases);
[mesh,contacts]=cp.JoinedClock('RITP',phases,q,starts,durations,c);
result.diagnostics.optimization_mesh=mesh;
result.diagnostics.mesh_passes{pass}=struct('contact_indices',mesh.contacts,'duration',mesh.t(end));
if isempty(mesh.contacts),break;end
redo=~cellfun(@isempty,contacts);
for k=find(redo(:))',active{k}=unique([active{k};contacts{k}]);end
if pass==o.maximumIterations,result.status.code='global_collision_iteration_limit';return;end
end
result.trajectory=q;result.solver=struct('success',true,'phase_count',numel(phases),'path_iterations',cellfun(@(a)a.iterations,phases));
result.status=struct('success',true,'code','solved','message','Polynomial QPs and common physical checks passed; sampled full-body collision checks completed.');
end
