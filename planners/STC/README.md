# STC

Safe travel corridors constrain the optimized maneuver. *Maneuver Planning for Automatic Parking with Safe Travel Corridors*, ECC, 2020.

At each of 400 nodes, eight discs on a four-by-two grid cover the vehicle. Each corridor expands in 0.03 m steps up to 3 m per side. If the initial disc center is obstructed, the builder can shift the center used to construct the corridor. This operation leaves the simulated vehicle state unchanged. Eleven tasks used such adjustments, with a largest recorded shift of 0.26 m.

In a [configured MATLAB session](../../SETUP.md#run-one-planner), run from the repository root.

~~~matlab
SetupCommonParking();
[result, record] = Run_STC(1, 1, tempname);
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial 1. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.
