# WGRRT

A two-stage tree planner generates the parking maneuver. [Method reference](https://doi.org/10.1109/COASE.2017.8256153).

Geometric waypoints guide a bidirectional kinematic tree. After pruning and value iteration, this implementation tries shorter Reeds–Shepp connections between sampled positions on the path.

Before replacing the retained path, the [candidate check](+wgrrt/CommitPath.m) verifies the swept vehicle footprint along the complete candidate and verifies all three endpoint errors. Each update saves the path and its shortcut statistics together. If the deadline interrupts validation, the previous verified path remains available. Its statistics describe progress through that update.

In a [configured MATLAB session](../../SETUP.md#run-one-planner), run from the repository root.

~~~matlab
SetupCommonParking();
[result, record] = Run_WGRRT(1, 1, tempname);
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial numbers 1 through 30. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.
