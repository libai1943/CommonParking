# DL_IAPS_PJSO

Iterative anchoring smooths the path before piecewise-jerk speed optimization. [Method reference](https://doi.org/10.1109/LRA.2020.3045925).

From the [engine directory](../../SETUP.md), run one trial in MATLAB.

~~~matlab
SetupCommonParking();
[result, record] = Run_DL_IAPS_PJSO(1, 1, fullfile(tempdir,'parking_raw'));
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial 1. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.

[Source reference](https://github.com/ApolloAuto/apollo/tree/v6.0.0/modules/planning/open_space/trajectory_smoother).
