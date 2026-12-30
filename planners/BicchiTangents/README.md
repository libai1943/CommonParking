# BicchiTangents

Bounded-curvature paths are constructed from tangent segments and circular arcs. [Method reference](https://doi.org/10.1109/ROBOT.1995.525466).

The planner searches a finite directed graph of tangent segments and circular arcs. Collision checks use the rectangular benchmark car. Shortest-path comparisons apply only within this graph. Exhausting the graph or the time budget cannot establish that the parking task itself is infeasible.

In a [configured MATLAB session](../../SETUP.md#run-one-planner), run from the repository root.

~~~matlab
SetupCommonParking();
[result, record] = Run_BicchiTangents(1, 1, tempname);
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial 1. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.
