# AntiY

Bidirectional search discourages short alternating maneuvers that form a Y-shaped path.

Use one deterministic search configuration across the twelve maps. Test candidate connections with the common vehicle and static polygons. The search adds 0.14 m per side to the common planning envelope and restricts steering to 0.60 rad.

[Source study](https://doi.org/10.1016/j.robot.2026.105618) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[antiYClear.m](../../planners/AntiY/antiYClear.m) · [antiYSearch.m](../../planners/AntiY/antiYSearch.m)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('AntiY',1,1,tempname);
~~~
