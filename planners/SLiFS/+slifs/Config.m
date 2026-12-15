function options=Config()
% Sun et al., TITS 2022, Algorithm 1 and Table I.
% "circles" counts stations along the long axis. The lifted point is
% the midpoint of the front pair. FeasibleSet constructs both rows.
options.nodes=400;options.circles=4;options.discPartitions=[4 2];options.clearance=0;
options.penalty=1e5;options.epsilon1=1e-3;options.epsilon2=1e-2;options.epsilon3=1;
options.initialRadius=4;options.minimumRadius=1e-3;
options.rho1=.2;options.rho2=.9;options.alpha=2.5;options.beta=2.5;
options.maxIterations=300;options.maxSeconds=200;options.maxInnerIterations=100;
options.initialTime=20;options.maxTime=100;options.smallRadius=.1;
options.qpMaxIterations=300;options.qpTolerance=1e-9;
base=hacg.Config();options.search=base.search;options.search.clearance=.01; % Remark 3 permits Hybrid A*.
options=cp.Tune('SLiFS',options);
assert(isequal(options.discPartitions(:),[4;2])&&options.circles==4);
options=cp.ApplyBudget(options);
end
