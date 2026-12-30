# SE2_NMPC

A nonlinear predictive formulation represents vehicle rotation on the planar motion group. [Method reference](https://doi.org/10.23919/ECC54610.2021.9654872).

For each static task the planner checks endpoint clearance, then runs a fresh hybrid A* search to initialize a single optimization over 399 intervals. The separation margin includes the vehicle radius times the squared wrapped heading change divided by eight. The common tracker executes the resulting reference. These trials assess the static planning subproblem and leave online replanning untested.

In a [configured MATLAB session](../../SETUP.md#run-one-planner), run from the repository root.

~~~matlab
SetupCommonParking();
[result, record] = Run_SE2_NMPC(1, 1, tempname);
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial 1. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.
