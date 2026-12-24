function result=Plan_SobolJoint(c)
% Yang et al., RAS 2025, Secs. 3.1-3.2, static obstacles and zero rear steer.
c=cp.PlanningCase(c);t=c.task;g=hacg.PrepareGeometry(c);v=c.vehicle;
result=cp.EmptyResult('SobolJoint',c.id,'trajectory');
q0=[t.x0 t.y0 t.theta0];qf=[t.xf t.yf t.thetaf];obs=cellfun(@(x)x.p,g.polygons,'UniformOutput',false);
op=struct('curvatureFraction',.865,'step',1.8,'radius',5.9,'shiftPenalty',5,'box',3.85,'yawDist',1.6,'N',5600,'clearance',.138);
result.diagnostics.settings=op;pad=op.clearance;
if ~hacg.FootprintFree([q0;qf],g,pad),result.status.code='endpoint';return;end
params=[v.lw+v.lf+pad,v.lr+pad,v.lb/2+pad,v.kappa_max*op.curvatureFraction,op.step,op.radius,op.shiftPenalty,op.box,op.yawDist,op.N,cp.Budget('remaining')-3];
[P,s]=sobolrs_mex(q0,qf,obs,params);
result.diagnostics.search=struct('iterations',s(1),'nodes',s(2),'parentChanges',s(3),'rewires',s(4), ...
 'goalEdges',s(5),'firstCandidateIteration',s(6),'firstCandidateTime',s(7),'searchTime',s(8),'treeCost',s(9));
if isempty(P),result.status.code='no_connection';return;end
d=cumsum(abs(P(:,1)));s=linspace(0,d(end),400)';
[xyz,kap]=cp.ArcPose(q0,P,s);idx=1+sum(s>=d(1:end-1)',2);
velocity=sign(P(idx,1));phi=atan(v.lw*kap(:));phi(1)=0;velocity([1 end])=0;
z=struct('t',s,'x',xyz(:,1),'y',xyz(:,2),'theta',unwrap(xyz(:,3)),'v',velocity,'phi',phi);
o=struct('nodes',400,'areaMargin',.01,'eliminateCorners',true,'maxCpuSeconds',min(35,cp.Budget('remaining')-3),'maxIterations',900);
result.diagnostics.seedArcs=P;result.diagnostics.seed=z;
[traj,solver,native]=SolveSobolOCP(c,z,o);result.solver=solver;result.diagnostics.nlp=native;
if ~solver.success,result.status.code='nlp_failed';result.status.message=solver.message;return;end
result.trajectory=traj;
result.status=struct('success',true,'code','solved','message','Sobol-RRT* seeded static triangle-area optimal control.');
end
