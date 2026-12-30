# LaumondRS

Nonholonomic local connections use Reeds-Shepp motions. [Method reference](https://doi.org/10.1109/70.326564).

In a [configured MATLAB session](../../SETUP.md#run-one-planner), run from the repository root.

~~~matlab
SetupCommonParking();
[result, record] = Run_LaumondRS(1, 1, tempname);
~~~

After a complete connection, the second-stage deadline becomes the smaller of twice the time to that connection and 100 seconds. Shortcut sampling reserves 10% of that deadline for returning the path, capped at one second. A random draw need not yield an accepted change. The trial ledger gives attempted draws and accepted shortcuts where recorded.

The arguments select the scene (1 through 12), trial and output directory. Use trial numbers 1 through 30. Omit the directory to return the result in memory. The [shared runner](../../RunRawPlanner.m) applies the [method settings](../../protocol/selected_settings.json) and saves native status separately from subsequent scoring.
