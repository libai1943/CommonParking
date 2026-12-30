# OSEHS

Orientation-aware space exploration guides a heuristic search. [Method reference](https://doi.org/10.1109/IVS.2015.7225838).

The search tries step factors of 0.5, 0.25, 0.125 and 0.0625 with a minimum step of 0.015 m. It divides the remaining search time among the remaining attempts and stops on a feasible path. A deadline can end the search before it tests every factor.

In a [configured MATLAB session](../../SETUP.md#run-one-planner), run from the repository root.

~~~matlab
SetupCommonParking();
[result, record] = Run_OSEHS(1, 1, tempname);
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial 1. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.
