# Sinusoid_RTR

The [global rotation–translation planner](https://doi.org/10.1155/2017/2521638) searches for a route around the obstacles on each call. The [sinusoidal steering law](https://doi.org/10.1109/CDC.1990.203994) connects local configurations. The connector tests both signs and reduced amplitudes, compares feasible connections by length and subdivides the guide when a local connection fails.

In a [configured MATLAB session](../../SETUP.md#run-one-planner), run from the repository root.

~~~matlab
SetupCommonParking();
[result, record] = Run_Sinusoid_RTR(1, 1, tempname);
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial numbers 1 through 30. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.
