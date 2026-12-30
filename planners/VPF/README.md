# VPF

A [virtual protection frame](https://doi.org/10.1049/itr2.12028) (VPF) represents the space occupied by the vehicle. The initial frames determine the separating directions used in the optimization. The coverage estimate uses the net turn over each interval. When the vehicle reverses inside an interval, the estimate can understate travel because the forward and reverse motions partly cancel.

In a [configured MATLAB session](../../SETUP.md#run-one-planner), run from the repository root.

~~~matlab
SetupCommonParking();
[result, record] = Run_VPF(1, 1, tempname);
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial 1. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.
