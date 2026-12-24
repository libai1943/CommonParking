function result=Plan_SCPSM(c)
% Liu et al., IEEE T-ITS (2026), DOI 10.1109/TITS.2026.3715511, III-A to III-C.
% Static semantic-map adapter. Neither a reference path nor an upstream planner is used.
c=cp.PlanningCase(c);t=c.task;cfg=BenchmarkConfig();v=c.vehicle;
result=cp.EmptyResult('SCPSM',c.id,'path');
q0=[t.x0 t.y0 t.theta0];qf=[t.xf t.yf t.thetaf]; g=hacg.PrepareGeometry(c);
par=struct('mapStep',.15,'boxHalfSize',[.90 .75],'obstacleInflation',.01, ...
 'kVertical',.65,'kParallel',2.15,'minimumK',.05,'adjustment',.05, ...
 'clearance',.11,'globalResolution',.30,'normalResolution',.15,'tightResolution',.11, ...
 'globalStep',.68,'localStep',.48,'yawBin',pi/36,'localYaw',pi/180,'checkStep',.035, ...
 'globalConnectEvery',4,'localConnectEvery',3,'steeringCount',3,'switchCost',.35, ...
 'reverseCost',.05,'steerCost',.5,'localWeight',1.65,'curvatureFraction',.87,'connectorLimit',4.5,'maxNodes',400000,'maxExpand',17000);
[P,template,parallel]=scpsmSlot(c);
if parallel && isfield(c.design,'goal_offset_from_doorway')
 par.kParallel=min(par.kParallel,c.design.goal_offset_from_doorway-norm(P(2,:)-P(3,:))/2); % aisle centre at the garage opening
end
result.diagnostics.settings=par;
if ~hacg.FootprintFree([q0;qf],g,par.clearance)
 result.status.code='endpoint_clearance';return;
end

[qp,det]=scpsmPose(P,qf,parallel,g,par);result.diagnostics.entry=det;
if isempty(qp),result.status.code='entry_blocked';return;end
[corridor,cd]=scpsmCorridor(g,q0,qp,par);
result.diagnostics.corridor=cd;
if ~cd.originValid,result.status.code='invalid_initial_box';return;end
[first,sd1]=scpsmSearch(q0,qp,g,par,par.globalResolution,corridor);
result.diagnostics.globalSearch=sd1;
if isempty(first),result.status.code='global_search_exhausted';return;end
% Match ordered corners to the template (III-C). Rigid SVD is exact in one pass.
pc=mean(P,1);qc=mean(template,1);[U,~,V]=svd((P-pc)'*(template-qc));
R=U*diag([1 sign(det2(U*V'))])*V';aligned=(P-pc)*R+qc;
ratio=polyarea(template(:,1),template(:,2))/polyarea(aligned(:,1),aligned(:,2));
ds=par.normalResolution;if ratio>1+1e-10,ds=par.tightResolution;end
result.diagnostics.match=struct('template',template,'rotation',R,'aligned',aligned,'areaRatio',ratio,'resolution',ds);
[second,sd2]=scpsmSearch(qp,qf,g,par,ds,[]);
result.diagnostics.localSearch=sd2;
if isempty(second),result.status.code='local_search_exhausted';return;end
result.path=cp.PathFromArcs(q0,[first;second],v,cfg.output.path_spacing_max_m);
result.status=struct('success',true,'code','path_found','message','Joined global and local searches at the parking start pose.');
result.solver.success=true;
end
function d=det2(X)
d=X(1,1)*X(2,2)-X(2,1)*X(1,2);
end



