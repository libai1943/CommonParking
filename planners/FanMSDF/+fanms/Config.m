function o=Config()
b=triangle.Config();o.search=b.search;
o.intervals=399;o.minimumTime=.1;o.maximumTime=100;
o.timeWeight=1;o.accelerationWeight=.35;o.steerWeight=.28;
o.margin=.016;o.tie=.0002;o.band=.36;o.turn=.25;
o.feasibilityTolerance=2e-6;o.solverTolerance=3.e-7;o.maxIterations=1150;o.maxCpuSeconds=91;
o=cp.ApplyBudget(o);
end