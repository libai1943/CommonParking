function ref = MakeReference(result,c)
% Common time attachment for paths; original timing for native trajectories.
ref=struct('kind',result.kind,'data',result.(result.kind));
if strcmp(result.kind,'path')
 p=result.path;
 if isfield(p,'geometry')&&strcmp(p.geometry.type,'cg_curvature')
  q=hacg.Profile(p,c.vehicle,30001,true);
 elseif isfield(p,'native_curvature')
  q=parking.CurvatureTiming(c,p,30001);
 elseif isfield(p,'geometry')&&strcmp(p.geometry.type,'piecewise_circular')
  local=c;local.task.x0=p.geometry.start(1);local.task.y0=p.geometry.start(2);local.task.theta0=p.geometry.start(3);
  arcs=struct('primitives',p.geometry.primitives);
  if any(strcmp(result.planner,{'LIOM_initial_path','VPF_seed','TPCKC_seed','SLiFS_initial_path','SE2_NMPC_seed','DFTPAV_seed','H_OBCA_initial_path','PSRO_seed'}))
   q=cp.GearRunTiming(local,arcs,30001,false);
  else
   q=parking.StoppedSteeringTiming(local,arcs,30001);
  end
 else
  q=parking.SampledCurvatureTiming(c,p,30001);
 end
 ref=struct('kind','trajectory','data',q,'tf',q.t(end),'heading_offset',0);return;
end
ref.tf=ref.data.t(end);
ref.heading_offset=2*pi*round((c.task.theta0-ref.data.theta(1))/(2*pi));
end
