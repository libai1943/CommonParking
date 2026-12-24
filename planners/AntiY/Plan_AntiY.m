function result=Plan_AntiY(c)
% Zang et al., Robotics and Autonomous Systems (2026) 105618.
% Bidirectional hybrid A* search, simultaneous minimum-cost frontiers,
% Reeds-Shepp bridge and hierarchical collision checks. No external seeds.
c=cp.PlanningCase(c);t=c.task;cfg=BenchmarkConfig();v=c.vehicle;
result=cp.EmptyResult('AntiY',c.id,'path');
q0=[t.x0 t.y0 t.theta0];qf=[t.xf t.yf t.thetaf]; g=hacg.PrepareGeometry(c);
p=struct('travel',.50,'maxSteer',.60,'steerBins',5,'reverse',5,'switching',10, ...
 'steering',1,'steerChange',10,'steerArea',5,'spacing',.035,'clearance',.14, ...
 'xyBin',.18,'yawBin',pi/36,'apron',2.50,'maxPairs',1500,'maxNodes',210000);
result.diagnostics.settings=p;
g.half=[v.length v.lb]/2+p.clearance;
g.radius=norm(g.half);g.offset=v.length/2-v.lr;
for j=1:numel(g.polygons)
 a=g.polygons{j};a.aabb=[min(a.p);max(a.p)];g.polygons{j}=a;
end
if ~antiYClear([q0;qf],g),result.status.code='endpoint_clearance';return;end
[primitives,info]=antiYSearch(q0,qf,g,p);
result.diagnostics.search=info;
if isempty(primitives),result.status.code='no_connection';return;end
result.path=cp.PathFromArcs(q0,primitives,v,cfg.output.path_spacing_max_m);
result.status=struct('success',true,'code','path_found','message','Joined the two minimum-cost frontier nodes with a free Reeds-Shepp curve.');
result.solver.success=true;
end
