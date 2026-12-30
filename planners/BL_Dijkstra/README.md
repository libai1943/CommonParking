# BL_Dijkstra

A discrete nonholonomic search expands feasible vehicle motions using a Dijkstra queue. Barraquand and Latombe, *Nonholonomic Multibody Mobile Robots: Controllability and Motion Planning in the Presence of Obstacles*, Algorithmica, 1993.

The native search stops at the goal cell and retains the actual endpoint. The common evaluator then tests this pose against the admission tolerances. An admitted plan earns an execution score only if the tracked vehicle avoids contact.

In a [configured MATLAB session](../../SETUP.md#run-one-planner), run from the repository root.

~~~matlab
SetupCommonParking();
[result, record] = Run_BL_Dijkstra(1, 1, tempname);
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial 1. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.
