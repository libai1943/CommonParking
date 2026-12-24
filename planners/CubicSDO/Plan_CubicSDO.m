function result=Plan_CubicSDO(c)
% Li et al., T-ITS 2016, Sections II, III-A/B. One offline solve.
cp.Budget('check');
o=triangle.Config();o.eliminateCorners=true;o.nodes=400;o.areaMargin=.028;
o.jerk=.5;o.kappaDot=.6;
o.D=[-2 -3 6 -1;1 -6 3 2;-2 9 -18 11]/6;
assert(norm(o.D*(0:3)'.^3-3*(1:3)'.^2)<1e-12);
result=cp.EmptyResult('CubicSDO',c.id,'trajectory');u=cp.InitialSearch(c,o.search);
if ~u.success,result.status.code='seed_failure';return;end
s=cp.OptimizationSeed(c,u,o.nodes);
o=cp.ApplyBudget(o);
[q,solver,n]=sdo163.Solve(c,s,o);
result.diagnostics=struct('options',o,'initial',s,'native',n);
result.solver=solver;
if ~isempty(q),result.trajectory=q;end
if solver.success,result.status=struct('success',true,'code','solved','message',solver.message);
else,result.status.code='optimization_failed';result.status.message=solver.message;end
end
