function result=Plan_FanMSDF(c)
% Fan, Murgovski, Liang and Elawad (2024), Eq.8 MSDF, (7), (11)-(13), (34).
% CommonParking adaptation to a uniform clock and multiple gear changes.
cp.Budget('check');
o=fanms.Config();result=cp.EmptyResult('FanMSDF',c.id,'trajectory');
raw=cp.InitialSearch(c,o.search);
if ~raw.success,result.status.code='seed_failure';return;end
s=cp.RateBoundedSeed(c,raw,o.intervals+1);
h=s.t(end)/o.intervals;z=[s.x s.y s.theta s.v s.phi];u=[diff(s.v)/h diff(s.phi)/h];
[U,W,frame]=fanms.Gates(c,z,o);
result.diagnostics=struct('options',o,'initial',s,'BtoO',U,'OtoB',W,'frames',frame);
[q,solver,native]=fanms.Solve(c,z,u,h,U,W,o);result.solver=solver;result.diagnostics.native=native;
if ~solver.success,result.status.code='optimization_failed';result.status.message=solver.message;return;end
result.trajectory=q;result.status=struct('success',true,'code','solved','message','Both vertex-edge switch rows, RK4, endpoint, vehicle and polygon checks passed.');
end