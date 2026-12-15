# RRTStarConnect

Two sampling trees grow and rewire until the planner constructs a connecting path. Klemm et al. (2015), Sec. III, Algorithms 5, 7 and 8.

From the [engine directory](../../SETUP.md), run one trial in MATLAB.

~~~matlab
SetupCommonParking();
[result, record] = Run_RRTStarConnect(1, 1, fullfile(tempdir,'parking_raw'));
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial numbers 1 through 30. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.
