# SmoothBiRRT

Two trees grow under smooth feedback and use a maneuver-pattern cost. [Method reference](https://doi.org/10.1109/CASE48305.2020.9216968).

From the [engine directory](../../SETUP.md), run one trial in MATLAB.

~~~matlab
SetupCommonParking();
[result, record] = Run_SmoothBiRRT(1, 1, fullfile(tempdir,'parking_raw'));
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial numbers 1 through 30. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.

[Source reference](https://github.com/sportdeath/motion_planning/tree/c4cc966b8c0fb2f12cf61272584756244766d96a).
