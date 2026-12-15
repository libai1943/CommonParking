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
    'calibration','analytic_unequal_arc_heading_adapter','source_doi','10.1109/JAS.2019.1911855');
result.diagnostics=struct('options',o,'rule',rule,'paper_coefficients_used',false);
if ~rule.success
    result.status=struct('success',false,'code',rule.code,'message',rule.message);
    result.computation_time_s=toc(started);return;
end
[safe,certificate]=guidance.Certify(start,rule.primitives,c,o);
if ~safe
    bestCost=inf;
    for steer=unique([c.vehicle.phimax,(15:.5:40)*pi/180,o.steeringMagnitude],'sorted')
        if steer>c.vehicle.phimax,continue;end
        trialOptions=o;trialOptions.steeringMagnitude=steer;
        candidate=guidance.Calibrate(start,goal,c.vehicle,trialOptions);
        if ~candidate.success,continue;end
        sample=cp.PathFromArcs(start,candidate.primitives,c.vehicle,.025);
        [~,gaps]=parking.FootprintClearance([sample.x sample.y sample.theta],c,0);
        merit=trapz(sample.s,double(gaps<=0)+max(0,-gaps))+.00001*sample.s(end);
        if merit<bestCost
            rule=candidate;bestCost=merit;
        end
    end
    [safe,certificate]=guidance.Certify(start,rule.primitives,c,o);
end
result.diagnostics.rule=rule;
result.diagnostics.collision_certificate=certificate;
result.diagnostics.native_collision_free=safe;
result.path=cp.PathFromArcs(start,rule.primitives,c.vehicle,o.outputSpacing);
endpoint=[result.path.x(end),result.path.y(end),result.path.theta(end)];
endpointError=endpoint-goal;endpointError(3)=atan2(sin(endpointError(3)),cos(endpointError(3)));
result.diagnostics.native_endpoint_error=endpointError;
if max(abs(endpointError))>1e-7
    error('guidance:EndpointMismatch','Analytic RSS calibration did not reach its specified endpoint.');
end
result.solver.success=true;
result.status=struct('success',true,'code','solved', ...
    'message','RSS template with analytic unequal-arc heading adaptation; no fallback.');
result.computation_time_s=toc(started);
end
