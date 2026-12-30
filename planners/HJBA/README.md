# HJBA

The planner uses Hamilton-Jacobi guidance and searches for a connecting maneuver. [Method reference](https://doi.org/10.1109/TVT.2026.3677282).

In a [configured MATLAB session](../../SETUP.md#run-one-planner), run from the repository root.

~~~matlab
SetupCommonParking();
[result, record] = Run_HJBA(1, 1, tempname);
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial numbers 1 through 30. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.

Each trial constructs its reachable set from the current task. Parallel bays use two approach phases. The trial seed controls sampling from the safe quadrant. The raw record links each index to its coordinates and reachability value. A second timed stage expands the sampled branches with a pool of at most 12 workers. The [trial ledger](../../results/trials400.json) records the seed, index digest and geometry check. When a branch returns a complete solution before the refinement deadline but the deadline interrupts collection, the runner retains that solution with the `native_incumbent` code. Branch counts are unavailable for that return. The number of branches collected can vary with worker scheduling even at fixed seeds. Run `check_hjba_samples` on the raw directory to check the samples independently. See [SETUP.md](../../SETUP.md).

Only feasible branches collected by the deadline compete for selection. On task 7 the guidance grid supplied 15 eligible points per call. Of the 351 trials with branch counts, 311 collected one branch and the largest set contained 11. The other nine trials retained a candidate without complete branch counts.
