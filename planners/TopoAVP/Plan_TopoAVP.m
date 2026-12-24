function result=Plan_TopoAVP(c)
% Liu et al., IEEE T-ITS 27(1), 2026. DOI 10.1109/TITS.2025.3628926
% Shared CommonParking geometry, hybrid A* search and OBCA subroutines.
% The scale pyramid, map fusion, topology and the resulting subqueries are
% built anew for each query. The entire chain is on the planner's clock.
c=cp.PlanningCase(c);t=c.task;
q0=[t.x0 t.y0 t.theta0];qf=[t.xf t.yf t.thetaf];g=hacg.PrepareGeometry(c);
result=cp.EmptyResult('TopoAVP',c.id,'trajectory');
o=struct('cell',.08,'levels',3,'tile',16,'padding',5.5,'preserve',.22, ...
 'minPts',3,'epsCells',1.65,'weights',[.18 1 .8],'kVertical',2.4,'kParallel',2.4, ...
 'clearance',.055,'tube',3.65,'localExtent',7.0,'steeringRatio',.9);
[P,~,parallel]=topoSlot(c);[qp,entry]=topoEntry(P,qf,parallel,g,o);
[route,atlas,detail]=topoMap(q0,qp,qf,g,o);
result.diagnostics=struct('entry',entry,'parameters',o,'pyramid',detail,'route',route);
if isempty(route),result.status.code='topology_unavailable';return;end
[s,legs]=topoLegs(c,q0,qf,route,atlas,o);
result.diagnostics.legs=legs;
if isempty(s),result.status.code='local_connection_failed';return;end
raw=struct('primitives',s,'success',true);
[raw.poses,raw.direction,raw.curvature,raw.signed_step]=parking.SamplePrimitives(q0,s,.02);
result.diagnostics.search=raw;
cp.Budget('check');
options=hobca.Config();options.nodes=400;options.clearance=.045;options.rateWeights=[.3 .3];
options.maxCpuSeconds=min(options.maxCpuSeconds,cp.Budget('remaining')-2);
initial=cp.OptimizationSeed(c,raw,options.nodes);
scale=options.referenceTimeMultiplier;initial.t=initial.t*scale;initial.v=initial.v/scale;initial.a=initial.a/scale^2;
polygons=parking.PolygonData(c);
[lambda,mu,distance]=hobca.DualSeed(c,[initial.x initial.y initial.theta],polygons);
[trajectory,solver]=hobca.Solve(c,initial,polygons,lambda,mu,options);
result.solver=solver;result.solver.search_success=true;
if ~isempty(trajectory),result.trajectory=trajectory;end
if solver.success,result.status=struct('success',true,'code','solved','message',solver.message);
else,result.status.code='optimization_failed';result.status.message=solver.message;end
result.diagnostics.initial=initial;result.diagnostics.initial_clearances=distance;
result.diagnostics.options=rmfield(options,'search');
end
function [q,d]=topoEntry(P,goal,parallel,g,o)
% Algorithm 1. The entry point is used only for projection onto the skeleton.
% For a parallel space the long axis is unoriented; align it to the target.
hits=zeros(1,4);b=P([2 3 4 1],:);

for k=1:4
 S=[P(k,:);b(k,:)];edge=S(2,:)-S(1,:);normal=[-edge(2) edge(1)];
 for j=1:numel(g.polygons)
  poly=g.polygons{j};A=[poly.axes;normal];a=S*A';z=poly.p*A';
  if all(max(a)>=min(z)-1e-10 & min(a)<=max(z)+1e-10),hits(k)=hits(k)+1;end
 end
end
[~,k]=min(hits);M=(P(k,:)+b(k,:))/2;e=b(k,:)-P(k,:);u=[-e(2) e(1)]/norm(e);
if parallel
 angle=atan2(e(2),e(1))+pi;
 if cos(angle-goal(3))<0,angle=angle+pi;end
 angle=atan2(sin(angle),cos(angle));kNom=o.kParallel;
else
 angle=goal(3);kNom=o.kVertical;
end
q=[M+kNom*u angle];d=struct('corners',P,'parallel',parallel,'edgeCollisionCounts',hits, ...
 'edge',k,'outward',u,'midpoint',M,'kNominal',kNom,'geometricPose',q);
end

