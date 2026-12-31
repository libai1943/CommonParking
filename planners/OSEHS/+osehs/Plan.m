function result=Plan(c)
cp.LiveStage('begin','guidance');
cp.Budget('check');
o=osehs.Config();result=cp.EmptyResult('OSEHS',c.id,'path');[route,exploration]=osehs.Explore(c,o);result.solver.exploration=exploration;
result.diagnostics=struct('options',o,'circle_path',route);
cp.LiveStage('finish','guidance',exploration);
if ~exploration.success,result.status.code=exploration.code;result.status.message='Orientation-aware circle exploration found no route within its finite limits.';return;end
clock=tic;attempts=cell(numel(o.stepFactors),1);pp=zeros(0,2);
notify=[];
if cp.Budget('full'),notify=@(arcs,cost)retain(c,route,o,arcs,cost);end
for j=1:numel(o.stepFactors)
 if cp.Budget('full'),remaining=cp.Budget('remaining');else,remaining=o.searchSeconds-toc(clock);end
 if remaining<=0,break;end
 [trial,attempts{j}]=osehs.Search(route,c,o,o.stepFactors(j),remaining/(numel(o.stepFactors)-j+1),notify);
 if attempts{j}.success,pp=trial;break;end
end
result.solver.search_attempts=attempts;
if isempty(pp),result.status.code='kinematic_search_failed';result.status.message='Circle-guided search exhausted its configured step refinements or resource bounds.';return;end
result=exportRoute(result,c,route,o,pp,attempts{j}.objective);
end

function retain(c,route,o,pp,value)
candidate=exportRoute(cp.EmptyResult('OSEHS',c.id,'path'),c,route,o,pp,value);
candidate.solver.native_cost=value;
cp.Incumbent('set',candidate);cp.Budget('first');
end

function result=exportRoute(result,c,route,o,pp,value)
start=[c.task.x0 c.task.y0 c.task.theta0];assert(osehs.ArcsFree(start,pp,c));
objective=osehs.PathCost(start,pp,route,o,c.vehicle.kappa_max);assert(abs(objective-value)<1e-7*(1+objective),'Extracted path cost disagrees with the search labels.');
result.solver.recomputed_objective=objective;result.path=cp.PathFromArcs(start,pp,c.vehicle,o.outputSpacing);
error=[result.path.x(end)-c.task.xf,result.path.y(end)-c.task.yf,result.path.theta(end)-c.task.thetaf];error(3)=atan2(sin(error(3)),cos(error(3)));assert(max(abs(error))<1e-6);
result.diagnostics.primitives=pp;result.solver.success=true;result.status=struct('success',true,'code','path_found','message','Directed-circle exploration and circle-guided heuristic search reached the task pose.');
end
