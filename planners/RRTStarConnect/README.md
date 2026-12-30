# RRTStarConnect

Two trees grow alternately and rewire their branches following Klemm et al. (2015), Sec. III, Algorithms 5, 7 and 8. The first connection starts the refinement clock. Search continues for a cheaper path until the iteration or time limit. A deadline return preserves a complete candidate but can omit the final iteration and node counts.

In a [configured MATLAB session](../../SETUP.md#run-one-planner), run from the repository root.

~~~matlab
SetupCommonParking();
[result, record] = Run_RRTStarConnect(1, 1, tempname);
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial numbers 1 through 30. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.
