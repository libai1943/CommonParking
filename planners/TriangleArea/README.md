# TriangleArea

Triangle-area inequalities test vehicle-obstacle separation at the optimization nodes. [Method reference](https://doi.org/10.1016/j.knosys.2015.04.016).

From the [engine directory](../../SETUP.md), run one trial in MATLAB.

~~~matlab
SetupCommonParking();
[result, record] = Run_TriangleArea(1, 1, fullfile(tempdir,'parking_raw'));
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial 1. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.
