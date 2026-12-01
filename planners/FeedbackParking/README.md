# FeedbackParking: four-phase virtual-car simulation

This is an independently written, source-informed implementation of:

L. Lin and J. J. Zhu, "Path Planning for Autonomous Car Parking," ASME Dynamic Systems and Control Conference, DSCC2018-9195, 2018. [Official DOI](https://doi.org/10.1115/DSCC2018-9195).

The implementation generates a geometric path by simulating virtual vehicles. It does not track a path supplied by another planner. It calls no search planner, numerical trajectory optimizer, or fallback. Results marked `solved` have passed native checks; this status is separate from success under the common execution evaluator.

## Source mechanism

The four phases follow Sections 3.1–3.5 of the paper (PDF pages 5–8):

1. Retrieve a virtual parked car using the line of sight tangent to an avoidance circle around a selected bay corner. With acute longitudinal-line error `gamma`, use `kappa = -K*gamma*U`, saturated in the bicycle yaw equation (Eq. 10).
2. Simulate the retrieved virtual car toward the aisle target line.
3. Simulate a virtual car from the task start toward the same line. Phases 2 and 3 use the augmented bicycle model (Eq. 5) and the switching law (Eq. 8):

   `d(kappa)/ds = K1*(xn-xtgt) - K2*sin(psi-pi/2)*U - K3*kappa`.

   Here `s` is unsigned traveled distance and `U` is the direction, +1 or -1. The curvature state is not itself clipped; the yaw equation uses its saturated value, as in the source.
4. Connect the two line-arrival poses with the unique quintic satisfying their positions, headings, and curvatures; reverse the goal-side virtual trace to obtain the parking path.

Upcoming full-body collision or working-boundary intersection reverses `U`, as in Section 3.5. If another reversal is required before the declared minimum dwell distance, the rollout fails. No alternate route or parameter candidate is substituted.

### A disclosed equation correction

The second-derivative connection condition printed on PDF page 8 has a positive sign. Differentiating the paper's own Eq. 4 gives, for its `xn(yn)` chart,

`d(xn)/d(yn) = cot(psi)` and `d²(xn)/d(yn)² = -kappa/sin(psi)^3`.

`Connect.m` uses this kinematically consistent negative sign. Its endpoint position, heading, and curvature are independently tested. This is a documented sign correction, not an additional planning mechanism.

## Parameters and vehicle mapping

| Item | Implementation | Evidence or adaptation |
|---|---|---|
| Line gains | `K1=0.9`, `K2=4.5`, `K3=15` | Paper PDF p. 8 |
| LOS gain | `K=10` | Paper PDF p. 8 |
| Corner-circle radius | `1.4 * half_width` | Paper Section 3.3 and p. 8 |
| Vehicle reference | Rear-axle midpoint, bicycle kinematics | Paper Eq. 2/4; common convention |
| Curvature bound | `tan(vehicle.phimax)/vehicle.lw` | Paper definition after Eq. 3, with the supplied vehicle |
| Original vehicle tests | Wheelbase 2.91 m; overhangs 1.14/0.97 m; width 1.86 m; steering limit 0.55 rad | Paper p. 8 |
| Common cases | Unchanged `BenchmarkConfig` vehicle | Explicit model-parameter substitution, not the original experimental vehicle |
| Integration | RK4, 0.01 m distance steps; midpoint and endpoint collision checks | Numerical implementation choice |
| Native clearance | 0.005 m sampled full-body gap | Implementation choice, not a quoted source value |
| Arrival tolerances | 0.02 m to target line, 0.01 rad heading, 0.001 rad LOS angle | Implementation choices; the paper allows positive tolerances but does not give these values |
| Minimum dwell | 0.02 m traveled distance | Implementation choice; the source assumes positive dwell without specifying its value |
| Limits | 180 m per phase, 40 switches, 90 s per phase | Explicit termination limits |
| Ready pose | Closest-approach crossing of the selected center/front reference on the LOS tangent | Numerical interpretation of the reference-on-circle construction described on p. 8 |

The planner returns a **path**, not a timed control trajectory. Steering-rate limits, longitudinal acceleration, zero-speed dwell, and execution tracking are not guaranteed by the source path model. Those are assessed by the common evaluation procedure. A steering discontinuity in retrieval is allowed by the source; it is not misreported as continuous steering during motion.

## Common-case geometry

`CommonGeometry.m` supplies a fixed and auditable geometric adapter for cases 1–4, whose designs explicitly identify parallel, perpendicular, or angled bays. This adapter does not inspect a planning result or try alternative parameters:

- Parallel-bay aisle direction follows the required final heading.
- For perpendicular/angled bays, the aisle direction is perpendicular to the axial mean of the two neighboring parked-vehicle long axes; its sign follows the start heading.
- The outward normal points from the goal toward the start side of the aisle.
- The exit corner is chosen from the outward-facing band of an obstacle on the positive aisle side. The closest positive-side vertex in that band is retained; the nearest resulting corner is used. Its obstacle and vertex indices are recorded.
- The target line lies 2.8 vehicle half-widths beyond that corner. This is a disclosed geometric adapter, not an assertion that the exact original target-line placement is known for these new scenes.
- The computational working rectangle encloses the input polygons and poses with one vehicle-length padding. It is not presented as a physical wall.
- An orthogonal transform, including a reflection if necessary, maps the geometry into the source coordinate convention. Curvature is mapped back with the determinant of that transform.

Cases 5–12 lack the particular single-bay/corner/aisle construction implemented here. They are reported as `not_applicable`, with case-specific missing assumptions in the JSON record. This does not claim that every imaginable extension of the paper would fail there. It prevents an undocumented route-selection extension from being passed off as the published method.

The paper's conditional attraction theorems are not claimed as global feasibility guarantees for these adapted, skewed scenes. Independent checks use `parking.FootprintClearance` on the complete vehicle body. Rollout and connection checks are sampled; they are not described as an exact continuous-time collision proof.

## CommonParking output adapter

Use `feedbackparking.ExportPlan(c)` for the common dispatcher. It calls the unchanged `feedbackparking.Plan(c)` and then applies `ResampleResult` only to a successful path. The native feedback laws, geometric adapter, gains, switching decisions, and quintic connection are untouched.

The native rollout and quintic samples have different arc-length spacing. The public schema requires **exactly uniform mileage intervals within each gear run**. The output adapter therefore constructs a uniform grid separately for each run, with fixed requested spacing at most 0.001 m. It retains total mileage, all cusp mileages, gear ordering, the exact task endpoints, and each cusp pose. Pose and unwrapped heading use linear interpolation in native mileage. Curvature is interpolated directly and converted back to steering using the common wheelbase; the original curvature bound is preserved without clipping or optimization.

This operation is output resampling, not path smoothing or feasibility repair. Native failures remain failures. Full-body clearance and the unmodified `cpe.ValidateResult` screen the exported path. `TestOutputAdapter` additionally checks between-export-node midpoints and measures position, heading, and curvature interpolation error at every original sample. All measurements are retained in `tests/artifacts/export12/output_adapter_audit.json`. A failed export is reported explicitly rather than altering the native path or the public validation rules.

## Tests and records

From MATLAB with this repository on the path:

```matlab
SetupCommonParking();
addpath(fullfile(pwd,'planners','FeedbackParking','tests'));
mechanism = TestFeedbackParking();
native = RunNativeCases();
audit = AuditNativePaths();
adapterAudit = TestOutputAdapter();
result = feedbackparking.ExportPlan(LoadCase(1));
```

- `TestFeedbackParking` checks the source line equilibrium and convergence, a collision-triggered direction change, and quintic endpoint curvature. It also runs reconstructed parallel and perpendicular mechanism examples.
- `PaperStyleCases` uses the source vehicle and Table 2 bay dimensions. Initial poses and exact wall offsets that are not numerically provided by the source are explicitly reconstructed. These examples are **not a numerical reproduction of the published figures**. An unsuccessful example remains in the record.
- `tests/artifacts/mechanism/mechanism.json` records those outcomes, with individual `.mat` files and plots.
- `tests/artifacts/native12/native12.json` records every common case, its geometry transform, corner indices/coordinates, target line, bounds, applicability, and native status.
- `AuditNativePaths` checks stored outputs independently at 0.002 m spacing for full-body collision, finite-difference bicycle tangency, curvature, and endpoints. It does not rerun or filter the planner and does not replace the common execution evaluator.
- `TestOutputAdapter` reads the frozen native test outputs, verifies uniform per-run spacing with the unchanged common validator, preserves every cusp, and checks interpolation errors and full-body clearance. The compact audit remains in `tests/artifacts/export12/`; the test regenerates its intermediate exported MAT fixtures on demand. The released common result files separately retain the evaluated exported paths, avoiding duplicate large fixtures in the current tree.

Only locally generated code, diagnostics, and plots belong in this method directory. Source-paper pages and copyrighted PDFs are not included.
