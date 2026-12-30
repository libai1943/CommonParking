# BetaPark

Cubic beta splines join the arcs of a parking maneuver with continuous curvature.

Supply a freshly generated arc chain to the spline stage and preserve direction changes. Check the resulting trajectory at its native samples.

[Source study](https://doi.org/10.1016/j.robot.2007.08.004) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[Plan_BetaPark.m](../../planners/BetaPark/Plan_BetaPark.m)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('BetaPark',1,1,tempname);
~~~
