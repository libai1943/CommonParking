function pool=PrepareWorkers()
% Workers are infrastructure. No task, seed or map is sent during startup.
options=hjba.Config();pool=gcp('nocreate');
if isempty(pool)
 cluster=parcluster('Processes');
 pool=parpool(cluster,min(options.maximumWorkers,cluster.NumWorkers));
end
assert(pool.NumWorkers<=options.maximumWorkers,'HJBA requires a pool of at most %d workers.',options.maximumWorkers);
end
