function result = ResampleResult(result,c,maxSpacing)
% Pure output resampling. Does not solve, smooth, shorten, or repair a path.
% Mileage, first/last poses, gear order and all cusps are exactly retained.
cp.Budget('check');
timer=tic;if nargin<3,maxSpacing=0.001;end
assert(maxSpacing>0&&maxSpacing<=0.05);
if ~result.status.success,return;end
p=result.path;assert(~isfield(p,'geometry'),'This adapter expects the native sampled path.');
cuts=[1;find(diff(p.gear)~=0)+1;numel(p.s)];
sourceHeading=unwrap(p.theta);sourceKappa=tan(p.phi)/c.vehicle.lw;
s=zeros(0,1);q=zeros(0,3);kap=zeros(0,1);gear=zeros(0,1);outCuts=1;
for j=1:numel(cuts)-1
    a=cuts(j);b=cuts(j+1);ix=a:b;
    n=max(1,ceil((p.s(b)-p.s(a))/maxSpacing));
    sj=linspace(p.s(a),p.s(b),n+1)';
    qj=interp1(p.s(ix),[p.x(ix),p.y(ix),sourceHeading(ix)],sj,'linear');
    kj=interp1(p.s(ix),sourceKappa(ix),sj,'linear');
    % Exact boundary values avoid numerical roundoff in retained task/cusps.
    qj(1,:)=[p.x(a),p.y(a),sourceHeading(a)];qj(end,:)=[p.x(b),p.y(b),sourceHeading(b)];
    kj(1)=sourceKappa(a);kj(end)=sourceKappa(b);
    if j>1,sj=sj(2:end);qj=qj(2:end,:);kj=kj(2:end);end
    s=[s;sj];q=[q;qj];kap=[kap;kj]; %#ok<AGROW>
    gear=[gear;repmat(p.gear(a),n,1)];outCuts(end+1,1)=numel(s); %#ok<AGROW>
end
out=p;out.s=s;out.x=q(:,1);out.y=q(:,2);out.theta=q(:,3);
out.phi=atan(c.vehicle.lw*kap);out.gear=gear;out.cusp_indices=outCuts;
% Compare the continuous piecewise-linear resampled representation at all
% original knots. This captures loss from crossing original slope changes.
back=interp1(s,[q,kap],p.s,'linear');
native=[p.x,p.y,sourceHeading,sourceKappa];
poseErr=back(:,1:3)-native(:,1:3);
spacingRange=zeros(numel(outCuts)-1,1);maxSteps=spacingRange;
for j=1:numel(outCuts)-1
    ds=diff(s(outCuts(j):outCuts(j+1)));
    spacingRange(j)=max(ds)-min(ds);maxSteps(j)=max(ds);
end
[safe,gap]=parking.FootprintClearance(q,c,0);
audit=struct('kind','uniform_per_gear_run_output_only','interpolation','linear pose and curvature in native mileage', ...
    'maximum_requested_spacing_m',maxSpacing,'source_samples',numel(p.s),'export_samples',numel(s), ...
    'source_cusps',cuts,'export_cusps',outCuts,'native_cusp_mileage',p.s(cuts), ...
    'export_cusp_mileage',s(outCuts),'gear_order_preserved',isequal(p.gear(cuts(1:end-1)),gear(outCuts(1:end-1))), ...
    'max_step_range_within_run_m',max(spacingRange),'max_step_m',max(maxSteps), ...
    'maximum_position_interpolation_error_m',max(vecnorm(poseErr(:,1:2),2,2)), ...
    'maximum_heading_interpolation_error_rad',max(abs(poseErr(:,3))), ...
    'maximum_curvature_interpolation_error_per_m',max(abs(back(:,4)-sourceKappa)), ...
    'maximum_export_curvature_per_m',max(abs(kap)), ...
    'sampled_full_body_clear',safe,'minimum_export_gap_m',min(gap), ...
    'native_feedback_core_changed',false);
assert(isequal(s(outCuts),p.s(cuts)),'A cusp mileage changed.');
assert(audit.gear_order_preserved,'Gear order changed.');
assert(max(abs(q([1,end],:)-native([1,end],1:3)),[],'all')<1e-12,'Task endpoints changed.');
assert(max(spacingRange)<1e-8&&max(maxSteps)<=0.05+1e-8,'Output spacing contract failed.');
result.path=out;result.diagnostics.output_adapter=audit;
result.computation_time_s=result.computation_time_s+toc(timer);
check=cpe.ValidateResult(result,c,BenchmarkConfig());
result.diagnostics.output_adapter.schema=check;
if ~safe
    result.status=struct('success',false,'code','export_interpolation_collision', ...
        'message','Output interpolation violated full-body clearance; no replanning or repair was performed.');
elseif ~check.valid
    result.status=struct('success',false,'code','export_schema_invalid','message',check.message);
end
end
