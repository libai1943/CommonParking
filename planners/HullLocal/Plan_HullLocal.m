function result=Plan_HullLocal(c)
cp.Budget('check');
o=hsupport.Config();result=cp.EmptyResult('HullLocal',c.id,'trajectory');previous=maxNumCompThreads(1);restore=onCleanup(@()maxNumCompThreads(previous)); %#ok<NASGU>
[z,u,h,planes]=hpocp.Initialize(c,o);result.diagnostics=struct('options',o,'initial_states',z,'initial_controls',u,'initial_h',h,'initial_planes',planes);
[q,solver,native]=hsupport.Solve(c,z,u,h,planes,o);result.solver=solver;result.diagnostics.native=native;
if ~isempty(q),result.trajectory=q;end
if ~solver.success,result.status.code='optimization_failed';result.status.message=solver.message;return;end
result.status=struct('success',true,'code','solved','message','Interval convex hull separation RK4 optimal control converged and passed its native equation checks.');
end



