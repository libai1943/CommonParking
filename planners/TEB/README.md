# TEB

A timed elastic band refines the motion and its duration. [Method reference](https://doi.org/10.1016/j.robot.2016.11.007).

In a [configured MATLAB session](../../SETUP.md#run-one-planner), run from the repository root.

~~~matlab
SetupCommonParking();
[result, record] = Run_TEB(1, 1, tempname);
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial numbers 1 through 30. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.

A fresh hybrid A* search initializes each trial. The planner also samples route topologies with the trial-specific random stream. It refines each band by sparse Levenberg–Marquardt steps on a 400-pose mesh. The final record identifies the selected topology and distinguishes accepted updates from a stationary termination.

The optimizer adjusts one common time step for all 399 intervals. Midpoint clearances are recorded for diagnosis and add no obstacle residual. The search explored alternative topologies in 32 of 360 trials. In every trial the selected band originated from the fresh hybrid A* search. The solver accepted 40 to 76 updates on these bands without issuing a convergence certificate.
