function result = Plan(c)
% Independently written RSS guidance-rule adapter, based on Tan et al. (2020).
% No search planner, trajectory optimizer, or fallback mechanism is called.
cp.Budget('check');
started=tic;
result=cp.EmptyResult('GuidanceRules',c.id,'path');
o=guidance.Config(c.vehicle);t=c.task;
start=[t.x0,t.y0,t.theta0];goal=[t.xf,t.yf,t.thetaf];
rule=guidance.Calibrate(start,goal,c.vehicle,o);
result.solver=struct('success',false,'method','three_action_RSS', ...
    'calibration','analytic_common_bicycle_adapter','source_doi','10.1109/JAS.2019.1911855');
result.diagnostics=struct('options',o,'rule',rule,'paper_coefficients_used',false);
if ~rule.success
    result.status=struct('success',false,'code',rule.code,'message',rule.message);
    result.computation_time_s=toc(started);return;
end
[safe,certificate]=guidance.Certify(start,rule.primitives,c,o);
result.diagnostics.collision_certificate=certificate;
if ~safe
    if certificate.collision_detected
        code='rule_collision';message='The single RSS candidate violates the common full-body clearance test.';
    else
        code='collision_certificate_inconclusive';message='The RSS candidate could not be certified within the stated subdivision limit.';
    end
    result.status=struct('success',false,'code',code,'message',message);
    result.computation_time_s=toc(started);return;
end
result.path=cp.PathFromArcs(start,rule.primitives,c.vehicle,o.outputSpacing);
endpoint=[result.path.x(end),result.path.y(end),result.path.theta(end)];
endpointError=endpoint-goal;endpointError(3)=atan2(sin(endpointError(3)),cos(endpointError(3)));
result.diagnostics.native_endpoint_error=endpointError;
if max(abs(endpointError))>1e-7
    error('guidance:EndpointMismatch','Analytic RSS calibration did not reach its specified endpoint.');
end
result.solver.success=true;
result.status=struct('success',true,'code','solved', ...
    'message','Fixed RSS guidance rules with disclosed common-bicycle parameter calibration; no fallback.');
result.computation_time_s=toc(started);
end
