function result = ReedsSheppBaseline(c)
% Obstacle-free minimum-length connection with an independent rejection check.
result = cp.EmptyResult('ReedsSheppBaseline',c.id,'path');
start = [c.task.x0 c.task.y0 c.task.theta0];
goal = [c.task.xf c.task.yf c.task.thetaf];
connection = reedsSheppConnection('MinTurningRadius',c.vehicle.turning_radius_min, ...
    'ReverseCost',1);
primitives = laumond.Shortest(connection,start,goal,c.vehicle.kappa_max);
result.diagnostics.primitives = primitives;
if ~laumond.ArcsFree(start,primitives,c)
    result.status.code = 'shortest_connection_collision';
    result.status.message = 'The shortest obstacle-free connection intersects an obstacle.';
    return
end
cfg = BenchmarkConfig();
result.path = cp.PathFromArcs(start,primitives,c.vehicle,cfg.output.path_spacing_max_m);
last = [result.path.x(end),result.path.y(end),result.path.theta(end)];
error = last-goal;
error(3) = atan2(sin(error(3)),cos(error(3)));
assert(max(abs(error))<1e-6,'Reeds-Shepp export misses the target pose.');
result.status = struct('success',true,'code','path_found', ...
    'message','Shortest obstacle-free connection passes the swept-body check.');
end
