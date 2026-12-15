function result = Plan(c)
cp.Budget('check');
options=liom.Config();result=cp.EmptyResult('LIOM',c.id,'trajectory');
partition=options.discPartitions;assert(size(partition,1)==1&&numel(partition)==2);
discs=cp.CoveringDiscs(c.vehicle,partition(1),partition(2));polygons=parking.PolygonData(c);
t=c.task;q=[t.x0 t.y0 t.theta0;t.xf t.yf t.thetaf];o=discs.offsets;
x=q(:,1)+cos(q(:,3))*o(:,1)'-sin(q(:,3))*o(:,2)';
y=q(:,2)+sin(q(:,3))*o(:,1)'+cos(q(:,3))*o(:,2)';
gap=cp.BoxObstacleDistance([x(:) x(:) y(:) y(:)],polygons)-discs.radius-options.clearance;
endpointGap=min(reshape(gap,2,discs.count),[],2);
result.solver=struct('disc_count',discs.count,'search_success',false);
result.diagnostics=struct('options',options,'endpoint_cover_clearance_excess',endpointGap);
if any(gap<0)
    result.status.code='endpoint_cover_blocked';
    result.status.message='The configured full-body disc cover cannot occupy a required endpoint with the configured clearance. No search or NLP was attempted.';
    return;
end
[seed,search]=liom.Initialize(c,options);result.solver.search_success=search.success;
if ~search.success,result.status.code='initialization_failed';result.status.message='Fault-tolerant search has no 2-D connection.';return;end
history=cell(0,1);current=seed;
for iteration=1:options.outerIterations
    [boxes,corridors]=liom.Corridors(c,current,discs,options);
    if ~corridors.success
        history{end+1}=struct('disc_count',discs.count,'code','corridor_failed','iteration',iteration);break; %#ok<AGROW>
    end
    [candidate,solver]=liom.Solve(c,current,boxes,discs,options);
    history{end+1}=struct('disc_count',discs.count,'iteration',iteration,'corridors',corridors,'solver',solver); %#ok<AGROW>
    result.solver=solver;result.solver.disc_count=discs.count;result.solver.outer_iterations=iteration;
    result.solver.search_success=true;result.solver.fault_tolerant_fallback=search.fallback_used;
    if ~isempty(candidate),result.trajectory=rmfield(candidate,{'cx','cy'});end
    if ~isempty(candidate)
      saved=result;saved.status=struct('success',false,'code','native_inner_candidate','message','Finite native LIOM iterate retained before the next corridor iteration.');
      saved.diagnostics.initialization=search;saved.diagnostics.attempts=history;best=cp.Incumbent('get');if isempty(best)||solver.infeasibility<best.solver.infeasibility,cp.Incumbent('set',saved);end
    end
    if solver.success&&solver.infeasibility<options.feasibilityTolerance
        result.status=struct('success',true,'code','solved','message','Native NLP solved and paper infeasibility tolerance satisfied.');break;
    end
    if ~solver.continue_outer,break;end
    current=candidate;
end
if ~result.status.success
    result.status.code='optimization_failed';result.status.message='LIOM did not meet native solve and paper feasibility criteria within the configured attempts.';
end
result.diagnostics=struct('initialization',search,'initial',seed,'attempts',{history}, ...
    'options',options,'endpoint_cover_clearance_excess',endpointGap);
if ~isempty(result.trajectory)
    p=result.trajectory;
    result.diagnostics.native_terminal_error=[p.x(end)-t.xf,p.y(end)-t.yf,atan2(sin(p.theta(end)-t.thetaf),cos(p.theta(end)-t.thetaf))];
end
end
