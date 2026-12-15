# BL_Dijkstra

A discrete nonholonomic search expands feasible vehicle motions using a Dijkstra queue. Barraquand and Latombe, *Nonholonomic Multibody Mobile Robots: Controllability and Motion Planning in the Presence of Obstacles*, Algorithmica, 1993.

From the [engine directory](../../SETUP.md), run one trial in MATLAB.

~~~matlab
SetupCommonParking();
[result, record] = Run_BL_Dijkstra(1, 1, fullfile(tempdir,'parking_raw'));
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial 1. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.
