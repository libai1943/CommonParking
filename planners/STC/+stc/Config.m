function options = Config()
% ECC 2020 fixed corridors. Common mesh uses 400 nodes, with a 4-by-2 cover.
options.nodes=400;
options.discPartitions=[4 2];
options.corridorStep=.1;options.corridorExtent=8;options.clearance=0;
options.maxIterations=1500;options.maxCpuSeconds=90;options.maxTime=50;
options.search=struct('xyResolution',.2,'thetaResolution',.2,'step',.7, ...
    'steeringSamples',3,'heuristicWeight',3,'reversePenalty',1, ...
    'switchPenalty',5,'maxExpanded',100000,'maxSeconds',180,'variableStep',false);
options=cp.Tune('STC',options);
options=cp.ApplyBudget(options);
end
