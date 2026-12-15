function q=OptimizationSeed(c,raw,N,mode)
% Both choices retain 400 uniform-time configurations and the same safe arcs.
% The algorithm may choose a phase-aligned or densely resampled stopped clock.
if nargin<4,mode='uniform_phase';end
if N==400
 assert(ismember(string(mode),["resampled_stopped","uniform_phase"]));
 q=cp.UniformStoppedSeed(c,raw,N);
elseif strcmp(mode,'resampled_stopped')
 dense=triangle.StoppedSteeringSeed(c,raw,max(3001,N));times=linspace(0,dense.t(end),N)';q=struct('t',times);
 for name={'x','y','theta','v','phi','a','omega'},key=name{1};q.(key)=interp1(dense.t,dense.(key),times,'linear');end
 q.v([1 end])=0;q.phi([1 end])=0;
else
 assert(strcmp(mode,'uniform_phase'));q=cp.UniformStoppedSeed(c,raw,N);
end
q.a([1 end])=0;q.omega([1 end])=0;
end
