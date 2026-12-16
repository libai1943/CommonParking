# Scoring a parking attempt

[Executable evaluator](local_tracking.py) · [Vehicle footprint test](scene_geometry.py) · [Configuration extraction](submission.py) · [Aggregation](aggregate.py)

## Completion and clocks

An attempt is valid when the solver stage returns a complete solution within **100 s**, its method-specific solver test passes and the open-loop output satisfies the common task checks. For an iterative solver the adapter reads its termination flag or recorded progress criterion. A coarse planner status can also include a separate dense quality diagnostic. The [exporter](ExportSceneReferences.m) uses the underlying solve status and keeps the original flag in the record. A planner reaching a goal cell must also pass the pose checks. `native_success` preserves the wrapper status and `success` records the common decision.

The submitted first pose and timed reference must match the prescribed start to 10⁻⁶ in m and rad, with initial speed within 10⁻⁶ m/s of zero. Open-loop position errors at the goal must be at most 5 cm **per coordinate**, with wrapped heading error at most 1°. The final speed must be within 0.01 m/s of rest. The checks include increasing time, finite samples, bounds on controls and states, continuity and the reachable distance under rest-to-rest acceleration limits. See `validity` in [local_tracking.py](local_tracking.py) for numerical tolerances. An invalid attempt contributes to time and success statistics only. The reference must start with straight front wheels (absolute tolerance 10⁻⁶ rad). Any contact at a submitted pose disqualifies the plan. A closed-loop contact adds cost. The tracker starts at the exact case pose with zero speed and steering.

The rear-axle reference vehicle has a 2.8 m wheelbase, 0.96 m front overhang, 0.929 m rear overhang and 1.942 m width. The limits are 2.5 m/s in both directions, 1 m/s² acceleration magnitude, 0.7 rad steering magnitude and 0.5 rad/s steering rate. A 1 cm planning allowance on each side leaves the physical footprint used in evaluation unchanged.

The random seed is `261210000 + 100 × case_id + trial` with one-based identifiers. Runs can coincide when a random refinement stage is never reached. For methods that continue improving an incumbent, the target refinement cutoff is min(100 s, twice the first-solution time). Completing and returning the result can add overhead. The 100 s validity limit applies to the solver stage alone, and measured times are retained even on overrun. Timing excludes offline preprocessing, worker pool startup, policy loading, tracking and scoring. HJBA uses up to eight workers and HOPE uses CPU inference. These are elapsed times on the test platform.

**Planning time.** Each attempt stores `planning_s = solver_stage_s + seed_search_s`. When a stored hybrid A* search supplies the initial path, [SeedClock](../+cp/SeedClock.m) charges its measured generation time once per call, even if the same file is read twice. The [registry](../protocol/shared_search.json) records the affected methods and times for this release. For all other calls the added term is zero. A search performed inside the measured solver is already on its clock. A combined planning time over 100 s may therefore be valid.

**Execution time.** `execution_s` is the difference between the last and first timestamps of the simulated closed-loop states. After consuming the reference, the same controller holds the final pose with zero target speed until the first control boundary with speed magnitude at most 0.01 m/s. The terminal phase starts with a fresh controller warm start. The simulation includes any partial interval at the end of the reference. `terminal_hold_s` and `final_speed_mps` record settling time and final speed. The 100-step guard raises an evaluation error if settling is incomplete. All published evaluations settled. The simulated duration alone enters `tf_cost` at 100 points per second. Planning time and the host time spent on simulation are separate from this quantity.

## Sampling and contact

The vehicle starts at the specified rear-axle pose with zero speed and a zero front-wheel angle. The first submitted pose and the timed starting state are checked at 1e-6 in metres, radians and m/s. A curved geometric path may require steering before motion, which is timed from straight wheels. The common numerical tolerance on the reference limits for speed, acceleration, steering angle and steering rate is 0.001 in the corresponding SI units. All planners use the same physical vehicle. The timed end speed and the simulated stopping speed must each have magnitude at most 0.01 m/s.

**Open loop.** For the [21 implementations with an optimization mesh](mesh_methods.json), evaluate the original 400 collision configurations at times `k T / 399`, including the two endpoints. The verifier checks the stored time grid. Internal solver variables or polynomial support nodes can differ in number. All other implementations use their submitted discrete poses, with one vote per pose. Time assignment, interpolation and display resampling add no open-loop votes. This measures contact at submitted configurations and makes no continuous-clearance guarantee.

**Closed loop.** The shared nonlinear model predictive controller tracks the time reference at 0.1 s intervals. It uses 20 prediction steps and a bounded bicycle model with fourth-order Runge–Kutta integration at steps of at most 1 ms. The [tracking weights](tracker_settings.json) are 1000, 1000, 500, 50 and 10 for x, y, heading, speed and steering. The terminal factor is 5. The input and input-change weights are both 0.0001. Evaluation counts every integrated pose, including the initial and final frames. Stored control updates reproduce this grid. A path receives a time law from [the reference builder](../evaluation/+cpe/MakeReference.m), including stopped steering where required. Submitted timed trajectories retain their clock. For HA_CG and shared circular search profiles, [gear-run timing](../+cp/GearRunTiming.m) keeps same-direction steering changes in motion. Initial steering from zero and steering changes at reversals take time. See the [timing convention](../README.md#timing-a-path).

For both tests the separating-axis calculation compares the physical vehicle rectangle with each convex obstacle. Contact counts once per configuration even if several obstacles touch the vehicle. Let `p` be the number of submitted poses in collision divided by the number checked and `q` the corresponding fraction of closed-loop frames. Both ratios lie in [0, 1].

## Cost

Each accepted plan has six additive terms. A 1% closed-loop contact fraction adds 10 points. A single contact at a submitted configuration precludes scoring.

| Workbook component | Definition |
|---|---|
| Time | 100 T, with closed-loop execution time T in seconds, including the terminal hold |
| Smoothness | 1 × ∫(a² + v²ω²) dt + 1 × ∫φ² dt + 5 × number of direction changes |
| Closed-loop collision | **1000 q** |
| Start pose | 100 × [(Δx / 0.01 m)² + (Δy / 0.01 m)² + (Δθ / 1°)²] at the open-loop start |
| Goal pose | The same penalty at the open-loop goal |
| Tracking | 10000 × (A + G) × (1 + 10000 r²) |

The smoothness integrals use executed acceleration a, speed v, steering rate ω and steering angle φ. Changes of speed sign are counted after discarding samples with |v| below 0.01 m/s. Planning wall time is reported separately from maneuver duration.

A is the sum of absolute triangle areas for the strips joining corresponding planned and executed positions. G is the time mean of squared position discrepancy plus squared wrapped heading discrepancy scaled by 2.8 m/rad before squaring. The last executed pose is projected onto the planned trace using that same squared pose distance. The latest closest sample determines the remaining fraction r of planned mileage. This continuous tracking term accounts for incomplete execution. There is no separate closed-loop goal test.

The [verification script](../verify_release.py) recomputes every cost. A retained zero open_collision_penalty field denotes that the submission passed the open-loop gate. The case reference is the lowest observed cost among runs with no detected contact in either check. Loss in percent equals 100 × max(J − J_best, 1000q) / J_best. The full charge for contact remains even when travel is fast enough to offset it in J. The [workbook](../results/CommonParking.xlsx) identifies the reference method and trial.

## Closed-loop goal region

The [goal diagnostic](goal_visit.py) checks every integrated frame against the prescribed target. The position region is a box extending 0.05 m in either direction along each world coordinate. The pose region also requires an absolute wrapped heading error of at most 1° at the same instant. This geometric diagnostic has no speed condition.

For each valid execution, [goal_visits.json](../results/goal_visits.json) records whether the vehicle ever entered each region, the first pose-entry time in seconds (null if never reached), final signed x and y errors in metres, final absolute heading error in degrees and the final pose test. Match records using the planner, case ID and trial. The [evaluation command](evaluate.py) returns these same quantities in `goal_visit` for fresh assessments and archived command replays. They provide evidence of completion without an additional term in J or a change to the original success flag.
