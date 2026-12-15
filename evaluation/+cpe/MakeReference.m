function ref = MakeReference(result,c)
% Common time attachment for paths; original timing for native trajectories.
ref=struct('kind',result.kind,'data',result.(result.kind));
if strcmp(result.kind,'path')
 p=result.path;
 if isfield(p,'native_curvature')
  q=parking.CurvatureTiming(c,p,30001);
 elseif isfield(p,'geometry')&&strcmp(p.geometry.type,'piecewise_circular')
  local=c;local.task.x0=p.geometry.start(1);local.task.y0=p.geometry.start(2);local.task.theta0=p.geometry.start(3);
  q=parking.StoppedSteeringTiming(local,struct('primitives',p.geometry.primitives),30001);
 else
  q=parking.SampledCurvatureTiming(c,p,30001);
 end
 ref=struct('kind','trajectory','data',q,'tf',q.t(end),'heading_offset',0);return;
end
ref.tf=ref.data.t(end);
ref.heading_offset=2*pi*round((c.task.theta0-ref.data.theta(1))/(2*pi));
end
