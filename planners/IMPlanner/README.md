# IMPlanner

A tiled distance field supports bidirectional search with variable step sizes.

Build the field from the full static map on the planner clock. Query a four-by-two disc cover. No streaming sensor updates are simulated.

Both queues accumulate motion cost along the path. The ranking adds a mean inverse-clearance term for the latest extension only. A grid heuristic also contributes to the forward queue. The resulting priority can differ from the accumulated motion cost.

[Source study](https://doi.org/10.1109/TIM.2025.3547534) · [Paper and code index](../../protocol/literature_map.csv) · [Results and evaluation](../../README.md#results-by-case)

[Plan_IMPlanner.m](../../planners/IMPlanner/Plan_IMPlanner.m)

After [setup](../../SETUP.md), run this example from the repository root in MATLAB. Choose a task number from 1 to 12. Use trial 1.

~~~matlab
SetupCommonParking();
[result, record] = RunRawPlanner('IMPlanner',1,1,tempname);
~~~
