# BOMP

In the [bilevel formulation](https://doi.org/10.1007/s41315-019-00109-z), the lower-level linear program measures geometric pseudodistance. Our trajectory problem uses bounded dual variables and inequalities on vehicle and obstacle vertices. It omits explicit lower-level primal variables and complementarity products. We decrease the relaxation parameter ε over successive solves. Equivalence to the full complementarity formulation at finite ε has not been established.

The trajectory uses 31 pseudospectral nodes. The solver interpolates the vehicle poses to 400 equally spaced times for the separation constraints.

In a [configured MATLAB session](../../SETUP.md#run-one-planner), run from the repository root.

~~~matlab
SetupCommonParking();
[result, record] = Run_BOMP(1, 1, tempname);
~~~

The arguments select the scene (1 through 12), trial and output directory. Use trial 1. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.
