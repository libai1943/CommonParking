# WadaPPR

The parking possibility region describes entry poses reachable by straight and circular maneuvers. We sample entry headings and turning radii, retain steering holds and add 0.041 m of clearance.

If the direct construction fails, this implementation searches for a new approach pose using up to three preliminary commands. Each expansion considers seven curvature settings and distances from 0.5 to 6.5 m at 0.5 m intervals. At each depth the search retains up to 3,700 nodes nearest the goal. Feasible entries are ranked by reversals, entry angle and length, in that order. Eight of the eleven successful plans used preliminary commands.

[Source study](https://doi.org/10.1109/TIE.2002.807690) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[Plan_WadaPPR.m](../../planners/WadaPPR/Plan_WadaPPR.m) · [wadappr_mex.cpp](../../planners/WadaPPR/wadappr_mex.cpp)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('WadaPPR',1,1,tempname);
~~~
