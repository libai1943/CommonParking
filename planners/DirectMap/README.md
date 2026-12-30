# DirectMap

Forward and backward control maps supply candidate connections for local control refinement.

Build the action tables from the rear-axle bicycle model. Index seven steering levels at 0.25 m and 5 degrees and refine the terminal connection. The search adds 0.13 m per side to the common planning envelope.

The search retains up to 400 coarse matches. For each match, it holds travel directions fixed and refines the last three steering commands on a 25-level grid. The cost of an arc is its absolute length times the sum of one, squared steering angle and absolute curvature. With no coarse match the planner skips refinement.

[Source study](https://doi.org/10.1109/TITS.2017.2687047) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[directmap_mex.cpp](../../planners/DirectMap/directmap_mex.cpp)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('DirectMap',1,1,tempname);
~~~
