function result = Plan(c)
% Dolgov et al., IJRR 2010: Hybrid A* search followed by nonlinear conjugate gradient.
cp.Budget('check');
options = hacg.Config();
result = cp.EmptyResult('HA_CG',c.id,'path');
stageClock=tic;
searchCase=c;searchCase.vehicle.kappa_max=options.searchCurvatureFraction*c.vehicle.kappa_max;
searchCase.vehicle.turning_radius_min=1/searchCase.vehicle.kappa_max;
searchCase.vehicle.phimax=atan(c.vehicle.lw*searchCase.vehicle.kappa_max);
geometry=hacg.Geometry(searchCase);raw = cp.InitialSearch(searchCase,options.search);
timings=struct('search_wall_s',toc(stageClock),'search_loop_s',raw.runtime, ...
    'heuristic_setup_s',raw.heuristic_setup_time,'cg_wall_s',0,'output_wall_s',0);
result.diagnostics.search=raw;result.diagnostics.timings=timings;
result.solver.search_success = raw.success;
if ~raw.success
    result.status.code = 'search_failed';
    result.status.message = 'Hybrid A* exhausted its search budget.';
    return;
end
stageClock=tic;[smoothed,details] = hacg.Smooth(c,raw,options.cg);
timings.cg_wall_s=toc(stageClock);stageClock=tic;
[result.path,mesh]=hacg.ContinuousPath(c,smoothed);
timings.output_wall_s=toc(stageClock);
result.status.success = true;
result.status.code = 'path_found';
result.status.message = 'A path is available; evaluation is independent of planner success.';
result.solver.coarse_cg_exitflag = 0;
result.solver.fine_cg_exitflag = 0;
if ~isempty(details.coarse.runs),result.solver.coarse_cg_exitflag=details.coarse.runs{end}.exitflag;end
if ~isempty(details.fine.runs),result.solver.fine_cg_exitflag=details.fine.runs{end}.exitflag;end
result.solver.retained_search_path = details.coarse.returned_input && details.fine.returned_input;
result.diagnostics.search = raw;
result.diagnostics.cg = details;
result.diagnostics.optimization_mesh=mesh;
result.diagnostics.timings=timings;
end
