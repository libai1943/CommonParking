function result=Plan(c)
cp.Budget('check');
o=dliaps.Config();result=cp.EmptyResult('DL_IAPS_PJSO',c.id,'trajectory');
previous=maxNumCompThreads(1);restore=onCleanup(@()maxNumCompThreads(previous)); %#ok<NASGU>
seedCase=c;seedCase.vehicle.kappa_max=o.searchCurvatureFraction*c.vehicle.kappa_max;
seedCase.vehicle.turning_radius_min=1/seedCase.vehicle.kappa_max;
seedCase.vehicle.phimax=atan(seedCase.vehicle.kappa_max*c.vehicle.lw);
raw=cp.InitialSearch(seedCase,o.search);result.solver.search_success=raw.success;
result.diagnostics=struct('options',o,'search',raw,'maneuvers',{{}});
if ~raw.success,result.status.code='search_failed';result.status.message='Hybrid A* initialization failed.';return;end
t=c.task;path=cp.PathFromArcs([t.x0 t.y0 t.theta0],raw.primitives,c.vehicle,o.spacing);
timer=tic;trajectory=[];
referenceClock=cp.ReferenceClock(diff(path.s(path.cusp_indices)),path.gear(path.cusp_indices(1:end-1)),c.vehicle,o.constraintNodes,o.minimumPoints);
nodeCounts=referenceClock.counts;
starts=zeros(size(nodeCounts));durations=zeros(size(nodeCounts));
active=cell(size(nodeCounts));redo=true(size(nodeCounts));
result.diagnostics.maneuvers=cell(size(nodeCounts));
for pass=1:o.maxCollisionIterations
trajectory=[];
for run=1:numel(path.cusp_indices)-1
 if redo(run)
 o.activeTimes=active{run};
 ids=path.cusp_indices(run):path.cusp_indices(run+1);s=linspace(path.s(ids(1)),path.s(ids(end)),nodeCounts(run))';
 assert(numel(s)==nodeCounts(run) && numel(s)>=o.minimumPoints,'Invalid phase mesh');
 if numel(s)>o.maxPoints,result.status.code='path_resource_limit';return;end
 reference=cp.ArcPose(path.geometry.start,raw.primitives,s);gear=path.gear(ids(1));
 [p,details]=dliaps.Smooth(reference,gear,c,o,timer);details.clearance=o.clearance;
 if ~details.success&&o.clearance>0&&toc(timer)<o.maxOptimizationSeconds
  firstAttempt=struct('code',details.code,'clearance',o.clearance);
  local=o;local.clearance=0;[p,details]=dliaps.Smooth(reference,gear,c,local,timer);
  details.clearance=0;details.preferred_margin_attempt=firstAttempt;
 end
 entry=struct('path',p,'smoothing',details,'speed',[],'speed_solver',[]);
 if isfield(details,'speed_solver')
  entry.speed=details.speed;entry.speed_solver=details.speed_solver;
  entry.smoothing=rmfield(details,{'speed','speed_solver'});
 end
 result.diagnostics.maneuvers{run}=entry;
 if ~details.success,result.status.code=['path_' details.code];result.status.message=sprintf('DL-IAPS failed in maneuver %d.',run);return;end
 else
  entry=result.diagnostics.maneuvers{run};p=entry.path;
 end
 speed=entry.speed;durations(run)=speed.t(end);
 q=dliaps.Trajectory(p,speed,c.vehicle,o);
 trajectory=dliaps.Join(trajectory,q,c.vehicle.wmax);
 starts(run)=trajectory.t(end)-durations(run);

end
trajectory=dliaps.Join(trajectory,[],c.vehicle.wmax);
[mesh,contacts]=cp.JoinedClock('DL_IAPS_PJSO',result.diagnostics.maneuvers,trajectory,starts,durations,c);
result.diagnostics.optimization_mesh=mesh;
result.diagnostics.mesh_passes{pass}=struct('contact_indices',mesh.contacts,'duration',mesh.t(end));
if isempty(mesh.contacts),break;end
redo=~cellfun(@isempty,contacts);
for run=find(redo(:))',active{run}=unique([active{run};contacts{run}]);end
if pass==o.maxCollisionIterations,result.status.code='global_collision_iteration_limit';return;end
end
result.trajectory=trajectory;result.solver.success=true;
result.status=struct('success',true,'code','solved','message','DL-IAPS and every piecewise-jerk QP passed native criteria; execution evaluation is separate.');
end
