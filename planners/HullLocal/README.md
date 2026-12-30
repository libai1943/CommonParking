# HullLocal

On each of the 399 intervals, a common separating plane for each obstacle constrains the corners of both endpoint footprints against the obstacle vertices. During a turn the rotating body can extend beyond the convex hull of those footprints. The constraint alone cannot certify clearance throughout the interval.

[Source study](https://doi.org/10.1109/TVT.2026.3736614) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[model_nlp.py](../../planners/HullLocal/model_nlp.py) · [Plan_HullLocal.m](../../planners/HullLocal/Plan_HullLocal.m)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('HullLocal',1,1,tempname);
~~~
