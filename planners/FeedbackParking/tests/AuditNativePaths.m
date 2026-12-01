function audit = AuditNativePaths()
% Independent checks of stored native output. No re-solving or filtering.
here=fileparts(mfilename('fullpath'));root=fileparts(fileparts(fileparts(here)));
addpath(root);SetupCommonParking();folder=fullfile(here,'artifacts','native12');
audit=repmat(struct('case_id',0,'native_success',false,'checked',false, ...
    'samples',0,'path_length',NaN,'cusps',NaN,'endpoint_error',[], ...
    'max_interval_curvature',NaN,'curvature_limit',NaN, ...
    'max_position_kinematic_defect',NaN,'dense_collision_free',false, ...
    'dense_minimum_gap',NaN,'dense_spacing',0.002, ...
    'warning','This is a native path audit, not a common execution-evaluator result.'),12,1);
for i=1:12
    st=load(fullfile(folder,sprintf('Case%02d.mat',i)));r=st.result;c=st.c;
    audit(i).case_id=i;audit(i).native_success=r.status.success;
    if ~r.status.success,continue;end
    p=r.path;ds=diff(p.s);th=p.theta;dth=diff(th);
    audit(i).checked=true;audit(i).samples=numel(p.s);
    audit(i).path_length=p.s(end);audit(i).cusps=nnz(diff(p.gear));
    audit(i).endpoint_error=[p.x(end)-c.task.xf,p.y(end)-c.task.yf, ...
        atan2(sin(th(end)-c.task.thetaf),cos(th(end)-c.task.thetaf))];
    audit(i).max_interval_curvature=max(abs(dth./ds));
    audit(i).curvature_limit=tan(c.vehicle.phimax)/c.vehicle.lw;
    mid=(th(1:end-1)+th(2:end))/2;
    defect=[diff(p.x)-ds.*p.gear.*cos(mid),diff(p.y)-ds.*p.gear.*sin(mid)];
    audit(i).max_position_kinematic_defect=max(vecnorm(defect,2,2));
    sd=unique([linspace(0,p.s(end),ceil(p.s(end)/0.002)+1)';p.s]);
    q=interp1(p.s,[p.x,p.y,p.theta],sd,'linear');
    [safe,gap]=parking.FootprintClearance(q,c,0);
    audit(i).dense_collision_free=safe;audit(i).dense_minimum_gap=min(gap);
    assert(safe,'Dense full-body collision audit failed.');
    assert(audit(i).max_interval_curvature<=audit(i).curvature_limit+2e-6,'Curvature exceeds physical limit.');
    assert(audit(i).max_position_kinematic_defect<2e-6,'Reference pose increments violate the bicycle tangent.');
    assert(max(abs(audit(i).endpoint_error))<1e-8,'Required endpoint mismatch.');
end
fid=fopen(fullfile(folder,'independent_native_audit.json'),'w','n','UTF-8');fprintf(fid,'%s\n',jsonencode(audit,PrettyPrint=true));fclose(fid);
end
