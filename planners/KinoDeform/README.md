# KinoDeform

Trajectory deformation attempts to connect two kinodynamic exploration trees. Lamiraux, Ferre and Vallee, *Kinodynamic Motion Planning: Connecting Exploration Trees Using Trajectory Optimization Methods*, ICRA, 2004.

From the [engine directory](../../SETUP.md), run one trial in MATLAB.

~~~matlab
SetupCommonParking();
[result, record] = Run_KinoDeform(1, 1, fullfile(tempdir,'parking_raw'));
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial numbers 1 through 30. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.
