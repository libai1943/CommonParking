# HullLocal

One separating plane per obstacle protects the convex hull of adjacent vehicle poses.

Constrain both sets of vehicle corners against all obstacle vertices on each of the 399 intervals.

[Source study](https://doi.org/10.1109/TVT.2026.3736614) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[model_nlp.py](../../planners/HullLocal/model_nlp.py) · [Plan_HullLocal.m](../../planners/HullLocal/Plan_HullLocal.m)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('HullLocal',1,1,tempname);
~~~
