# JuniorCG

The free-space planner refines steering controls by conjugate gradients.

Apply the Junior free-space smoothing stage to a freshly searched route. Exclude the road-driving stack and check the fitted trajectory at 400 configurations. The internal margin is 0.0002 m.

[Source study](https://doi.org/10.1002/rob.20258) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[juniorOutput.m](../../planners/JuniorCG/juniorOutput.m) · [Plan_JuniorCG.m](../../planners/JuniorCG/Plan_JuniorCG.m)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('JuniorCG',1,1,tempname);
~~~
