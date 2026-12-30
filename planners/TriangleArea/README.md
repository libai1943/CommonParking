# TriangleArea

Triangle-area inequalities test vehicle-obstacle separation at the optimization nodes. [Method reference](https://doi.org/10.1016/j.knosys.2015.04.016).

For each vehicle corner and obstacle vertex, the [initial geometry](+triangle/AttachAreaBranches.m) selects the edges that contribute positively to the area test. The optimizer keeps that set fixed. As a point rounds a corner, the selected inequalities can exclude a position that lies outside the polygon.

In a [configured MATLAB session](../../SETUP.md#run-one-planner), run from the repository root.

~~~matlab
SetupCommonParking();
[result, record] = Run_TriangleArea(1, 1, tempname);
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial 1. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.
