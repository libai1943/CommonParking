function q=OptimizationSeed(c,raw,N,mode)
% Use one uniform clock, retaining exact reversals in all initial meshes.
if nargin>=4,assert(ismember(string(mode),["uniform_phase","resampled_stopped"]));end
q=cp.GearRunTiming(c,raw,N,true);
q.a([1 end])=0;q.omega([1 end])=0;
end
