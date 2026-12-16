function PrepareSafeSeeds(fractions)
SetupCommonParking();maxNumCompThreads(1);cp.Budget('stop');
if nargin<1,fractions=.8;end
root=getenv('COMMONPARKING_SEED_OUTPUT');if isempty(root),root=fullfile(fileparts(mfilename('fullpath')),'data','shared_seeds_1cm');end
for fraction=fractions
 folder=fullfile(root,sprintf('f%03d',round(100*fraction)));if ~isfolder(folder),mkdir(folder);end
 for id=1:12
  target=fullfile(folder,sprintf('Case%d.mat',id));if isfile(target),continue;end
  actualCase=LoadCase(id);c=cp.PlanningCase(actualCase);physical_vehicle=c.vehicle;searchCase=c;
  task=c.task;obstacle=c.obstacle;planning_body_buffer_m=c.planning_body_buffer_m;
  searchCase.vehicle.kappa_max=fraction*c.vehicle.kappa_max;
  searchCase.vehicle.turning_radius_min=1/searchCase.vehicle.kappa_max;
  searchCase.vehicle.phimax=atan(c.vehicle.lw*searchCase.vehicle.kappa_max);vehicle=searchCase.vehicle;
  o=hacg.Config();o.search.maxSeconds=99;o.search.clearance=0;o.search.collisionStep=.005;o.search.steeringSamples=5;custom=getenv('COMMONPARKING_SEED_STEERING_SAMPLES');if ~isempty(custom),o.search.steeringSamples=str2double(custom);end;o.search.maxExpanded=200000;
  clock=tic;raw=parking.SearchHybridAStar(searchCase,o.search,hacg.Geometry(searchCase));
  search_wall_s=toc(clock);generation_wall_s=search_wall_s;certClock=tic;certificate=struct('swept_body_safe',false);
  if raw.success
   start=[c.task.x0 c.task.y0 c.task.theta0];spacing=.002;
   q=parking.SamplePrimitives(start,raw.primitives,spacing);[~,gap]=parking.FootprintClearance(q,actualCase,0);
   radius=hypot(max(c.vehicle.lr,c.vehicle.lw+c.vehicle.lf),c.vehicle.lb/2);
   bound=spacing/2*(1+radius*searchCase.vehicle.kappa_max);
   err=q(end,:)-[c.task.xf c.task.yf c.task.thetaf];err(3)=atan2(sin(err(3)),cos(err(3)));
   certificate=struct('swept_body_safe',min(gap)>bound&&max(abs(err))<1e-6, ...
    'spacing_m',spacing,'minimum_sampled_sat_gap_m',min(gap),'between_sample_motion_bound_m',bound, ...
    'certified_clearance_lower_bound_m',min(gap)-bound,'terminal_error',err, ...
    'curvature_fraction',fraction,'search_margin_m',o.search.clearance);
   certificate_wall_s=toc(certClock);generation_wall_s=search_wall_s+certificate_wall_s;
   path=cp.PathFromArcs(start,raw.primitives,c.vehicle,.05);
   initial_trajectory=cp.OptimizationSeed(c,raw,400);
   assert(certificate.swept_body_safe,'Common seed failed swept-body or endpoint certificate.');
   save(target,'raw','vehicle','physical_vehicle','certificate','path','initial_trajectory','search_wall_s','certificate_wall_s','generation_wall_s','task','obstacle','planning_body_buffer_m','-v7');
  else,save([target '.failed.mat'],'raw','vehicle','physical_vehicle','generation_wall_s');end
  fprintf('SEED f%.2f case %d: native=%d certificate=%s time=%.3f\n',fraction,id,raw.success,jsonencode(certificate),generation_wall_s);
 end
end
end
