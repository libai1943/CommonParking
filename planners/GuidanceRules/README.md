# RSS guidance rules: independent mechanism implementation

This module implements the **fixed three-action guidance mechanism** described by J. Tan, C. Xu, L. Li, F.-Y. Wang, D. Cao, and L. Li, “Guidance Control for Parallel Parking Tasks,” *IEEE/CAA Journal of Automatica Sinica*, 7(1), 301–306, 2020, [doi:10.1109/JAS.2019.1911855](https://doi.org/10.1109/JAS.2019.1911855).

It is independently written benchmark code, not the authors' software and not a numerical reproduction of their published results. In particular, its vehicle model and parameter calibration are explicitly adapted below. It provides a knowledge/rule-based **mechanism baseline**, with a deliberately restricted domain. No other planner, optimizer, roadmap, search tree, learned model, or fallback supplies its path.

## Correspondence with the paper

| Paper location (PDF page) | Published mechanism | This implementation |
|---|---|---|
| Section II, Fig. 1, p. 2 | Drive straight forward to SP; reverse at fixed right steering to critical heading CAP; reverse at opposite steering to a parallel final pose | Exactly this three-action order; reflected left parking uses the mirrored signs. `Calibrate.m` produces its three signed-length/curvature primitives. |
| Section III, p. 3 | Set a steering magnitude, then choose SP and critical angle; the tested example uses 35 degrees and critical angles in [0,90] degrees | Fixed `min(35 degrees, common maximum steering)` and critical angle at most 90 degrees. One calibrated candidate, without searching alternative steering magnitudes. |
| Equations (4) and (5), p. 3 | Empirical original-vehicle rules `x0 = 0.3*LB+6`, `theta[deg] = 0.5*delta[deg]+31`; typical `y0=1.4 m` | Preserved verbatim in `PaperRules.m` for inspection, but **not used** to claim transfer to the larger common vehicle or a prescribed terminal pose. |
| Appendix, pp. 4–5 | CG-based lateral dynamic model, original length 3.7 m and width 1.8 m | Replaced by the benchmark rear-axle bicycle model and all common body dimensions. This is a material adaptation, not claimed equivalence with the original dynamic rollout. |
| Equations (1)–(3), pp. 2–3 | Three berth-boundary feasibility checks | Replaced by `parking.FootprintClearance` against all supplied polygons, with an adaptive continuous-arc clearance certificate. This checks the single rule candidate; it never creates a different path. |

## Common-model calibration

The original empirical intercepts were fitted for a specific vehicle and berth. Reusing them after changing the reference point, dimensions, and terminal specification would silently change their meaning. Instead, the common adapter calibrates the **same action template** analytically.

In a frame aligned with the common initial/goal heading, let the required displacement be `(d_long, d_lat)`, and `R = wheelbase/tan(delta)`. A reverse pair with equal, opposite steering and critical angle `theta` yields longitudinal displacement `-2 R sin(theta)` and lateral magnitude `2 R (1-cos(theta))`. Therefore:

```
theta = acos(1 - abs(d_lat)/(2*R))
forward_distance = d_long + 2*R*sin(theta)
```

The switch point is the initial pose advanced by `forward_distance`. The two reverse distances are each `-R*theta`. Their steering signs depend only on the side of the target. This closed-form calibration is adapter code; it is **not** presented as the paper's equations (4) or (5), nor as a new algorithmic contribution. It preserves the rule's original sequence but changes how its parameters are assigned.

## Scope and reported failure

The initial and terminal headings must already be parallel (tolerance `1e-8 rad`). The paper's straight preparation does not specify a general orientation-changing maneuver, so none is invented. A nonzero lateral insertion is required; the critical angle must be no more than 90 degrees; and SP must be reachable by forward straight motion. If any condition fails, the adapter returns a specific `unsupported_*` status and no path. A colliding candidate returns `rule_collision`; a finite-budget clearance uncertainty returns `collision_certificate_inconclusive`. There is no search for another route, repeated maneuver, or collision-avoidance correction. Failure on general benchmark scenes is an expected limitation of the template and is recorded, not concealed.

Steering changes discontinuously at SP and CAP. The native output is a geometric path with its exact piecewise-circular geometry and gear switch; it does not pretend to satisfy steering-rate, acceleration, or execution-time limits. The host's common evaluator must separately realize and assess it. CAP is a steering change during the reverse run, not a gear reversal. The preparation-to-reverse junction is the only gear reversal. No time-optimality, completeness, or general parking-success claim is made.

The full-body certificate uses the shared separating-axis lower bound at interval midpoints. During half an arc interval of mileage `ds/2`, any body point travels at most `(1+rho*abs(kappa))*ds/2`, with `rho` the largest rear-axle-to-corner distance. A gap exceeding this bound plus `0.01 m` certifies that interval. Otherwise it subdivides or returns an explicit unresolved status. Actual overlapping samples are rejected. Thus a coarse path plot alone never establishes collision freedom.

## Native checks and use

From MATLAB:

```matlab
addpath('path/to/CommonParking');
SetupCommonParking();
addpath('path/to/CommonParking/planners/GuidanceRules/tests');
summary = TestGuidanceRules();
records = RunNativeCases();
c = LoadCase(1);
result = guidance.Plan(c);
```

`TestGuidanceRules` checks a conventional parallel-slot example, mirror symmetry, all three unsupported-condition failures, body-obstacle rejection without fallback, and 24 independently integrated RK4 endpoint checks. It also checks the recorded paper-rule coefficients. `RunNativeCases` calls the native adapter for all 12 immutable benchmark cases and writes each result plus a JSON status table under `tests/artifacts/native12`. These are native outcomes, not unified-evaluator outcomes. The dispatcher, main README, original result sets, and manuscript are not modified by this module.

## Recorded native results (2026-12-02)

MATLAB R2024a passed the domain tests and all 24 independent RK4 endpoint checks (largest absolute endpoint error `3.43e-13`). The explicit parallel-slot fixture uses the common vehicle and a 9 m unobstructed slot opening; its full-body separation lower bound was `0.2429 m`. This fixture is a mechanism test, not an additional benchmark case and not the paper's original numerical experiment.

All 12 frozen CommonParking tasks returned `unsupported_heading`: none has parallel initial and terminal headings. Consequently this module is archived as a **domain-restricted reusable mechanism example**, and **does not establish knowledge-based family coverage on the 12-case benchmark**. Extending it by inventing an alignment planner would change the published rule, so no such extension was added. The exact native status list and MAT outputs are retained under `tests/artifacts/native12/`; no unified execution results have been produced for this module.
