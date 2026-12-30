# StateRoadmap

A multiresolution roadmap connects guide intervals with paired arcs or clothoids.

Construct a common guide layout in start and goal coordinates. Estimate feasible intervals numerically and allow the search to choose their order.

[Source study](https://doi.org/10.1109/TIV.2017.2769882) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[Plan_StateRoadmap.m](../../planners/StateRoadmap/Plan_StateRoadmap.m)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('StateRoadmap',1,1,tempname);
~~~
