# LamirauxSmooth

The method constructs a smooth path for a car-like vehicle. [Method reference](https://doi.org/10.1109/70.954762).

The registered front end runs a fresh hybrid A* search at 80% of the vehicle’s curvature limit. It samples the guide at intervals of at most 0.3 m. If this search fails, it tries a direct geometric edge and then a bidirectional tree. Planning time includes this guidance step.

The local planner subdivides the guide, fits curves and tries randomized shortcuts. The number of attempts depends on the remaining time. A deadline return can omit the final shortening statistics.

In a [configured MATLAB session](../../SETUP.md#run-one-planner), run from the repository root.

~~~matlab
SetupCommonParking();
[result, record] = Run_LamirauxSmooth(1, 1, tempname);
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial numbers 1 through 30. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.
