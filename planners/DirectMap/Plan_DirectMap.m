function result=Plan_DirectMap(c)
% Liu et al., IEEE T-ITS 2017, Sections II.B-D and III.A.
% Deterministic two-ended control-to-trajectory mapping with a fine suffix.
c=cp.PlanningCase(c);t=c.task;g=hacg.PrepareGeometry(c);cfg=BenchmarkConfig();v=c.vehicle;
result=cp.EmptyResult('DirectMap',c.id,'path');
q0=[t.x0 t.y0 t.theta0];qf=[t.xf t.yf t.thetaf];obs=cellfun(@(x)x.p,g.polygons,'UniformOutput',false);
op=struct('curvatureFraction',1.0,'step',1.6,'K1half',3,'K2half',12,'nAdjust',6,'nDock',5,'stops',16,'keep',400,'tol',.25,'clearance',.13);
result.diagnostics.settings=op;pad=op.clearance;
if ~hacg.FootprintFree([q0;qf],g,pad),result.status.code='endpoint';return;end
params=[v.lw+v.lf+pad,v.lr+pad,v.lb/2+pad,v.lw,v.phimax*op.curvatureFraction,op.step,op.K1half,op.K2half,op.nAdjust,op.nDock,op.stops,op.keep,cp.Budget('remaining')-3,op.tol];
[P,s]=directmap_mex(q0,qf,obs,params);
result.diagnostics.search=struct('startNodes',s(1),'endNodes',s(2),'buildTime',s(3),'matchReadyTime',s(4),'compared',s(5),...
 'coarseMatches',s(6),'testedSuffixes',s(7),'matchedSuffixes',s(8),'criterion',s(9),'searchTime',s(10),'timedOut',s(11));
if s(11)>0,result.status.code='timeout';return;end
if isempty(P),result.status.code='no_connection';return;end
result.diagnostics.commands=P;
result.path=cp.PathFromArcs(q0,P,v,cfg.output.path_spacing_max_m);r=result.path;
if max(abs([r.x(end)-t.xf r.y(end)-t.yf]))>.05 || abs(atan2(sin(r.theta(end)-t.thetaf),cos(r.theta(end)-t.thetaf)))>pi/180
 result.status.code='geometry';return
end
result.status=struct('success',true,'code','solved','message','Direct search found an admissible sequence of steering commands.');
result.solver.success=true;
end
