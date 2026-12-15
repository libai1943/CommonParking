function metric=CandidateMetric(q,solver,c)
if isempty(q),metric=[Inf Inf Inf];return;end
v=c.vehicle;excess=max([max(abs(q.phi))-v.phimax,max(abs(q.v))-v.vmax,max(abs(q.a))-v.amax,max(abs(q.omega))-v.wmax]);
[~,gap]=parking.FootprintClearance([q.x q.y q.theta],c,0);objective=q.t(end);if isfield(solver,'objective'),objective=solver.objective;end
metric=[double(excess>.001),sum(gap<=0),objective];
end
