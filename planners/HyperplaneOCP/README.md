# HyperplaneOCP

Separating hyperplanes represent collision avoidance in the optimal control problem. [Method reference](https://doi.org/10.1109/TITS.2024.3436045).

For each obstacle, both ends of a time interval share a separating plane. Two lower bounds on the separation reserve account for bounded vehicle motion and the change in heading. These extra constraints can exclude trajectories that would pass independent separation tests at the nodes.

In a [configured MATLAB session](../../SETUP.md#run-one-planner), run from the repository root.

~~~matlab
SetupCommonParking();
[result, record] = Run_HyperplaneOCP(1, 1, tempname);
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial 1. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.
