function result=Plan(c)
cp.Budget('check');
o=ppocp.Config();result=cp.EmptyResult('PointPotentialOCP',c.id,'trajectory');
[local,points,frame]=ppocp.Frame(c,o);N=o.nodes(1);stages={};checks={};
if isfield(o,'warmStart')&&o.warmStart
 search=hacg.Config();raw=cp.InitialSearch(c,search.search);result.diagnostics.search=raw;
 if ~raw.success,result.status.code='initialization_failed';return;end
 initial=cp.OptimizationSeed(c,raw,N);times=linspace(0,initial.t(end),N)';
 xy=[interp1(initial.t,initial.x,times),interp1(initial.t,initial.y,times)];xy=(xy-frame.origin)*frame.R';
 theta=interp1(initial.t,initial.theta,times)-frame.angle;
 v=interp1(initial.t,initial.v,times);phi=interp1(initial.t,initial.phi,times);
 states=[xy,theta,v,phi]';z=[states(:);initial.t(end)];
 if strcmp(o.backend,'ipopt-full')
  [z,info]=ppocp.FullSolve(local,N,points,z,o);
 else
  [z,info]=ppocp.Solve(local,N,points,z,o);
 end
 check=ppocp.MeshCheck(z,points,c.vehicle,o);
 [result.trajectory,native]=ppocp.Output(z,c.vehicle,frame,o);
 result.solver=info;result.diagnostics.native=native;result.diagnostics.mesh_check=check;result.diagnostics.options=o;result.diagnostics.local_points=points;
 if info.success&&check.passed,result.status=struct('success',true,'code','solved','message','Native point-potential NLP and dense mesh checks passed with the common warm start.');
 else,result.status.code='ocp_or_mesh_check_failed';result.status.message='Native point-potential NLP or dense residual check did not pass.';end
 return
end
[z,info]=ppocp.Solve(local,N,zeros(0,2),ppocp.Guess(local,N,o,false),o);info.stage='obstacle_free_cold';stages{end+1}=info;
if ~info.success
    [z,info]=ppocp.Solve(local,N,zeros(0,2),ppocp.Guess(local,N,o,true),o);info.stage='obstacle_free_perturbed_retry';stages{end+1}=info;
end
success=info.success;code='initialization_failed';
if success
    success=false;code='ocp_failed';
    for mesh=1:numel(o.nodes)
        if mesh>1
            q=ppocp.Dense(z,c.vehicle,linspace(0,z(end),o.nodes(mesh)));z=[q(:);z(end)];N=o.nodes(mesh);
        end
        [z,info]=ppocp.Solve(local,N,points,z,o);info.stage='obstacle_ocp';stages{end+1}=info;
        if ~info.success,code='ocp_failed';break;end
        check=ppocp.MeshCheck(z,points,c.vehicle,o);checks{end+1}=check; %#ok<AGROW>
        if check.passed,success=true;break;end
        code='mesh_tolerance_failed';
    end
end
[result.trajectory,native]=ppocp.Output(z,c.vehicle,frame,o);
result.solver=struct('success',success,'stages',{stages});
result.diagnostics=struct('options',o,'native',native,'local_points',points,'mesh_checks',{checks});
if success
    result.status=struct('success',true,'code','solved','message','Point-potential SQP converged and passed sampled mesh-accuracy checks.');
else
    result.status.code=code;result.status.message='The required SQP or mesh-accuracy stage did not succeed within the disclosed configuration.';
end
end
