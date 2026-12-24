function result=Plan_PointGap(c)
cp.Budget('check');
o=ptgap.Config();result=cp.EmptyResult('PointGap',c.id,'trajectory');previous=maxNumCompThreads(1);restore=onCleanup(@()maxNumCompThreads(previous)); %#ok<NASGU>
[z,u,h,planes]=hpocp.Initialize(c,o);planes=[planes;planes(end,:,:)];result.diagnostics=struct('options',o,'initial_states',z,'initial_controls',u,'initial_h',h,'initial_planes',planes);
[q,solver,native]=ptgap.Solve(c,z,u,h,planes,o);result.solver=solver;result.diagnostics.native=native;
if ~isempty(q),result.trajectory=q;end
if ~solver.success,result.status.code='optimization_failed';result.status.message=solver.message;return;end
result.status=struct('success',true,'code','solved','message','Node-wise separating plane RK4 optimal control converged and passed its native equation checks.');
end


