function [initial,details]=Initialize(path,c,o)
cp.Budget('check');
if isfield(o,'stoppedSeed')&&o.stoppedSeed
 raw=struct('primitives',path.geometry.primitives);initial=cp.OptimizationSeed(c,raw,o.nodes);
 details=struct('intervals',o.nodes-1,'initial_time_s',initial.t(end),'uniform_time_mesh',true,'bounded_steering_stop_warm_start',true);return;
end
seed=cp.EmptyResult('TPCKC_seed',c.id,'path');seed.path=path;ref=cpe.MakeReference(seed,c);N=o.nodes-1;o.resamplingTime=ref.tf/N;
assert(N<=o.maximumIntervals,'Initialization exceeds the disclosed interval resource cap.');scale=N*o.resamplingTime/ref.tf;
time=(0:N)'*o.resamplingTime;query=time/scale;initial=cpe.ReferenceAt(ref,query,c.vehicle);
% Fit time-parameterized splines separately within each direction run. All
% raw path cusps are spline endpoints, never averaged across a reversal.
times=cp.GearTimes(ref,path);
for j=1:numel(times)-1
 mask=query>=times(j)&query<=times(j+1)+1e-12;
 knots=unique([times(j);ref.data.t(ref.data.t>times(j)&ref.data.t<times(j+1));times(j+1)]);
 samples=cpe.ReferenceAt(ref,knots,c.vehicle);
 for field={'x','y','theta'},name=field{1};initial.(name)(mask)=spline(knots,samples.(name),query(mask));end
end
initial.t=time;initial.v=initial.v/scale;initial.a=initial.a/scale^2;initial.phi(:)=0;initial.omega(:)=0;
details=struct('intervals',N,'original_pmp_time_s',ref.tf,'initial_time_s',time(end),'time_rounding_scale',scale,'spline_per_gear_run',true,'steering_initialized_zero',true);
end
