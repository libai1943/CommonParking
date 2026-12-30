# ArtRef

The artificial-reference controller solves coupled actual and artificial trajectory problems without a hard terminal pose constraint. [Method reference](https://doi.org/10.1109/TASE.2026.3680207).

From the [engine directory](../../SETUP.md), run one deterministic trial in MATLAB.

~~~matlab
SetupCommonParking();
[result, record] = Run_ArtRef(1, 1, tempname);
~~~

The planner performs hybrid A* search for the current request and constructs its own 400-sample reference. Each of 400 receding-horizon solves uses a 24-step prediction, bounded speed and steering increments, and separating lines for the vehicle footprint and every obstacle. The two error terms in Eq. (7) compare the actual motion with the artificial reference and the artificial reference with the requested motion. For convex polygons, a separating line with normal of norm at most one certifies the same positive gap as the polytope dual constraints. The input grid uses a duration scale of 3.55 and 18 terminal holds. The separation gap is 0.007 m in addition to the common planning envelope. The first command has zero steering and zero speed. The final steering is free.

Set `COMMONPARKING_PYTHON` to the Python executable with CasADi, NumPy and SciPy. Set `COMMONPARKING_HSL` to the absolute path of the HSL library providing MA57. Use `COMMONPARKING_HSL_DEPS` for additional dependency directories. The launcher uses a separate working directory per call. The second stage includes interpreter startup and all rolling solves. Every solve must succeed with a finite result and a maximum residual of at most 1e-6. The 400 computed samples form the submission to the common evaluator, which runs independently.
