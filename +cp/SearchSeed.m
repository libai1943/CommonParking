function raw=SearchSeed(c,returnPartial)
if nargin<2,returnPartial=false;end
% The planner supplies the pose pair. The benchmark fixes the car and envelope.
actual=LoadCase(c.id);
assert(isequaln(actual.obstacle,c.obstacle),'Wrong obstacle set for seed.');
actual.task=c.task;
sc=cp.PlanningCase(actual);v=sc.vehicle;
sc.vehicle.kappa_max=.8*v.kappa_max;
sc.vehicle.turning_radius_min=1/sc.vehicle.kappa_max;
sc.vehicle.phimax=atan(v.lw*sc.vehicle.kappa_max);
cfg=hacg.Config();o=cfg.search;o.clearance=0;o.collisionStep=.005;
o.returnPartial=returnPartial;o.steeringSamples=5;o.maxExpanded=200000;o.maxSeconds=min(99,cp.Budget('remaining'));
timer=tic;
raw=parking.SearchHybridAStar(sc,o,hacg.Geometry(sc));
raw.search_wall_s=toc(timer);raw.shared_initialization=false;
raw.certificate=struct('swept_body_safe',false);
if ~raw.success,return;end
timer=tic;start=[c.task.x0 c.task.y0 c.task.theta0];spacing=.002;
q=parking.SamplePrimitives(start,raw.primitives,spacing);
[~,gap]=parking.FootprintClearance(q,actual,0);
bound=spacing/2*(1+hypot(max(v.lr,v.lw+v.lf),v.lb/2)*sc.vehicle.kappa_max);
err=q(end,:)-[c.task.xf c.task.yf c.task.thetaf];err(3)=atan2(sin(err(3)),cos(err(3)));
raw.certificate=struct('swept_body_safe',min(gap)>bound&&max(abs(err))<1e-6, ...
 'spacing_m',spacing,'minimum_sampled_sat_gap_m',min(gap),'between_sample_motion_bound_m',bound, ...
 'certified_clearance_lower_bound_m',min(gap)-bound,'terminal_error',err,'curvature_fraction',.8);
raw.certificate_wall_s=toc(timer);
raw.success=raw.success&&raw.certificate.swept_body_safe;
end
