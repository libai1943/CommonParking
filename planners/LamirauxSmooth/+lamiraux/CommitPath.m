function saved=CommitPath(c,result,pieces,o,info)
% Commit a complete smooth path including the lengths of its actual slices.
saved=result;
saved.path=lamiraux.Export(pieces,c.vehicle,o.outputSpacing);
x=saved.path;
err=[x.x(end)-c.task.xf,x.y(end)-c.task.yf,x.theta(end)-c.task.thetaf];
err(3)=atan2(sin(err(3)),cos(err(3)));
assert(max(abs(err))<1e-6,'The composed path misses the goal.');
for j=1:numel(pieces)
 assert(lamiraux.Certify(pieces(j),c,o,true),'Continuous local-curve validation failed.');
end
saved.status=struct('success',true,'code','native_incumbent','message','Verified smooth path retained.');
saved.solver.success=true;saved.solver.native_cost=x.s(end);
if nargin<5
 info=struct('initial_length',x.s(end),'final_length',x.s(end),'attempts',0,'accepted_shortcuts',0,'time_s',0);
end
saved.solver.shortening=info;
saved.diagnostics.pieces=pieces;
cp.Budget('check');
cp.Incumbent('set',saved);
cp.Budget('first');
end
