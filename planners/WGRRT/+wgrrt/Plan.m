function result=Plan(c)
cp.Incumbent('clear');
cp.LiveStage('begin','search');
cp.Budget('check');
o=wgrrt.Config();result=cp.EmptyResult('WGRRT',c.id,'path');state=rng;restore=onCleanup(@()rng(state));rng(cp.TrialSeed(o.seedBase+c.id),'twister'); %#ok<NASGU>
[W,geometric]=wgrrt.Waypoints(c,o);result.solver.geometric=geometric;result.diagnostics=struct('options',o,'waypoints',W);
cp.LiveStage('finish','search',geometric);
if ~geometric.success,result.status.code='geometric_search_failed';result.status.message='Geometric RRT did not find the waypoint chain within its budget.';return;end
connection=reedsSheppConnection('MinTurningRadius',1/c.vehicle.kappa_max,'ForwardCost',1,'ReverseCost',1);
[graph,search]=wgrrt.Search(W,c,o,connection,result);result.solver.search=search;result.diagnostics.graph=graph;
if ~search.success,result.status.code=search.code;result.status.message='Waypoint-guided kinematic bi-RRT did not connect every waypoint.';return;end
[pp,value]=wgrrt.ValuePath(graph);result.solver.value_iteration=value;
result=wgrrt.CommitPath(c,result,pp);
start=[c.task.x0 c.task.y0 c.task.theta0];
[pp,shortening]=wgrrt.Shorten(start,pp,c,o,connection,result);
result=wgrrt.CommitPath(c,result,pp,shortening);
result.solver.success=true;result.status=struct('success',true,'code','path_found','message','Waypoint-guided bi-RRT, value iteration and exact collision-checked RS shortening completed.');
end
