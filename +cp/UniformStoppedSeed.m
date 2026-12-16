function initial=UniformStoppedSeed(c,raw,N)
% Compatibility entry point for the common gear-run seed.
initial=cp.OptimizationSeed(c,raw,N);
end
