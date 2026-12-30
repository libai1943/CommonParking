# WadaPPR

A feasible parking region identifies straight and circular entry maneuvers and additional reversals.

Approximate the region by sampling radii and entry headings and solving the connecting geometry. Retain the requested steering holds. The additional internal margin is 0.041 m.

[Source study](https://doi.org/10.1109/TIE.2002.807690) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[Plan_WadaPPR.m](../../planners/WadaPPR/Plan_WadaPPR.m) · [wadappr_mex.cpp](../../planners/WadaPPR/wadappr_mex.cpp)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('WadaPPR',1,1,tempname);
~~~
