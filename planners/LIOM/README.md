# LIOM

Lightweight iterative optimization updates the trajectory and its collision constraints. [Method reference](https://doi.org/10.1109/TITS.2021.3109011).

The optimizer builds corridors for eight discs on a four-by-two grid at 400 nodes. If hybrid A* search returns an explicit partial path with a valid frontier, a two-dimensional A* search can supply the tail. A complete path rejected by the swept-body check is ineligible for this step. None of the twelve recorded calls used tail completion.

In a [configured MATLAB session](../../SETUP.md#run-one-planner), run from the repository root.

~~~matlab
SetupCommonParking();
[result, record] = Run_LIOM(1, 1, tempname);
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial 1. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.
