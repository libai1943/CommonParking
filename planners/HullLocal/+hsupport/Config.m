function o=Config()
% TVT 2026, section VI-B. Normalization removes arbitrary scale.
o.search=struct('xyResolution',.2,'thetaResolution',pi/36,'step',.5, ...
 'collisionStep',.04,'clearance',.01,'heuristicWeight',1,'switchPenalty',1.5, ...
 'reversePenalty',.05,'maxExpanded',100000,'maxSeconds',180,'analyticEvery',5, ...
 'steeringSamples',3,'variableStep',true,'stepScale',.1,'maximumStep',1);
o.intervals=399;o.minimumTime=.1;o.maximumTime=600;
o.timeWeight=1;o.accelerationWeight=2;o.steeringRateWeight=4;
o.supportTolerance=.006;
o.feasibilityTolerance=1e-6;o.solverTolerance=1e-6;o.maxIterations=2000;o.maxCpuSeconds=95;
o=cp.ApplyBudget(o);
end



