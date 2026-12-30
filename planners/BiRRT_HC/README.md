# BiRRT_HC

Bidirectional tree expansion uses hybrid-curvature steering. [Method reference](https://doi.org/10.1109/ITSC.2017.8317757).

Before the first random draw, the planner tries to connect the two roots using its hybrid-curvature steering function. A feasible direct connection starts the refinement clock. Different seeds can therefore produce the same initial path. Deadline returns identify the retained path but can omit final expansion and rewiring counts.

In a [configured MATLAB session](../../SETUP.md#run-one-planner), run from the repository root.

~~~matlab
SetupCommonParking();
[result, record] = Run_BiRRT_HC(1, 1, tempname);
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial numbers 1 through 30. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.

The native steering code adapts [steering_functions](https://github.com/hbanzhaf/steering_functions/tree/79b9217697b681d953768ea0d95a9307bd312a0e). The adapted subset retains the [Apache-2.0 license](native/steering_functions/LICENSE), [notices](native/steering_functions/NOTICE) and [third-party terms](native/steering_functions/3rd-party-licenses.txt).
