# BetaPark

The planner fits cubic beta splines separately to each run of a freshly searched arc chain. It joins arcs with continuous curvature within a run. At a reversal the car can steer at rest before starting the next run. The speed profile accounts for the steering-rate limit.

The fit tries up to eight fractions of the spacing bound and checks steering and vehicle clearance at the samples. If the bound is too small to try a fit, `spline_spacing_exhausted` identifies the affected run and reports its spacing bound and maximum absolute curvature.

[Source study](https://doi.org/10.1016/j.robot.2007.08.004) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[Planner entry](Plan_BetaPark.m) · [Spline fitting and spacing checks](+betapark/FitArcChain.m)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('BetaPark',1,1,tempname);
~~~
