# StateRoadmap

A multiresolution roadmap connects guide intervals with paired arcs or clothoids. The layout uses the start and goal coordinate frames. The search estimates feasible intervals numerically and chooses their order. A retained interval indicates that its samples passed the geometric tests. Feasibility at every point of the interval remains unproven.

[Source study](https://doi.org/10.1109/TIV.2017.2769882) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[Plan_StateRoadmap.m](../../planners/StateRoadmap/Plan_StateRoadmap.m)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('StateRoadmap',1,1,tempname);
~~~
