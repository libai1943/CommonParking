# Scoring a parking attempt

[Executable evaluator](local_tracking.py) · [Vehicle footprint test](scene_geometry.py) · [Configuration extraction](submission.py) · [Aggregation](aggregate.py)

## Completion and clocks

An attempt is valid when the solver stage returns a complete solution within **100 s**, its method-specific solver test passes and the open-loop output satisfies the common task checks. For an iterative solver the adapter reads its termination flag or recorded progress criterion. A coarse planner status can also include a separate dense quality diagnostic. The [exporter](ExportSceneReferences.m) uses the underlying solve status and keeps the original flag in the record. A planner reaching a goal cell must also pass the pose checks. `native_success` preserves the wrapper status and `success` records the common decision.

Open-loop position errors at the start and goal must each be at most 5 cm **per coordinate**, with wrapped heading error at most 1°. The initial and final speeds must be within 0.01 m/s of rest. The checks include increasing time, finite samples, bounds on controls and states, continuity and the reachable distance under rest-to-rest acceleration limits. See `validity` in [local_tracking.py](local_tracking.py) for numerical tolerances. An invalid attempt contributes to time and success statistics only. Neither a collision nor closed-loop terminal deviation changes this decision.

The rear-axle reference vehicle has a 2.8 m wheelbase, 0.96 m front overhang, 0.929 m rear overhang and 1.942 m width. The limits are 2.5 m/s in both directions, 1 m/s² acceleration magnitude, 0.7 rad steering magnitude and 0.5 rad/s steering rate. A 1 cm planning allowance on each side leaves the physical footprint used in evaluation unchanged.

The random seed is `261210000 + 100 × case_id + trial` with one-based identifiers. Runs can coincide when a random refinement stage is never reached. For methods that continue improving an incumbent, the target refinement cutoff is min(100 s, twice the first-solution time). Completing and returning the result can add overhead. The 100 s validity limit applies to the solver stage alone, and measured times are retained even on overrun. Timing excludes offline preprocessing, worker pool startup, policy loading, tracking and scoring. HJBA uses up to eight workers and HOPE uses CPU inference. These are elapsed times on the test platform.

**Planning time.** Each attempt stores `planning_s = solver_stage_s + seed_search_s`. When a stored hybrid A* search supplies the initial path, [SeedClock](../+cp/SeedClock.m) charges its measured generation time once per call, even if the same file is read twice. The [registry](../protocol/shared_search.json) records the affected methods and times for this release. For all other calls the added term is zero. A search performed inside the measured solver is already on its clock. A combined planning time over 100 s may therefore be valid.

**Execution time.** `execution_s` is the difference between the last and first timestamps of the simulated closed-loop states. After consuming the reference, the same controller holds the final pose with zero target speed until the first control boundary with speed magnitude at most 0.01 m/s. The terminal phase starts with a fresh controller warm start. The simulation includes any partial interval at the end of the reference. `terminal_hold_s` and `final_speed_mps` record settling time and final speed. The 100-step guard raises an evaluation error if settling is incomplete. All published evaluations settled. The simulated duration alone enters `tf_cost` at 100 points per second. Planning time and the host time spent on simulation are separate from this quantity.

## Sampling and contact

**Open loop.** For the [21 implementations with an optimization mesh](mesh_methods.json), evaluate the original 400 collision configurations at times `k T / 399`, including the two endpoints. The verifier checks the stored time grid. Internal solver variables or polynomial support nodes can differ in number. All other implementations use their submitted discrete poses, with one vote per pose. Time assignment, interpolation and display resampling add no open-loop votes. This measures contact at submitted configurations and makes no continuous-clearance guarantee.

**Closed loop.** The shared nonlinear model predictive controller tracks the time reference at 0.1 s intervals. It uses 20 prediction steps and a bounded bicycle model with fourth-order Runge–Kutta integration at steps of at most 1 ms. The [tracking weights](tracker_settings.json) are 1000, 1000, 500, 50 and 10 for x, y, heading, speed and steering. The terminal factor is 5. The input and input-change weights are both 0.0001. Evaluation counts every integrated pose, including the initial and final frames. Stored control updates reproduce this grid. A path receives a time law from [the reference builder](../evaluation/+cpe/MakeReference.m), including stopped steering where required. Submitted timed trajectories retain their clock.

For both tests the separating-axis calculation compares the physical vehicle rectangle with each convex obstacle. Contact counts once per configuration even if several obstacles touch the vehicle. Let `p` be the number of submitted poses in collision divided by the number checked and `q` the corresponding fraction of closed-loop frames. Both ratios lie in [0, 1].

## Cost

The total cost is the sum of these seven terms. Lower is better. The two collision terms grow linearly from zero with no fixed surcharge. For instance, four contacts among 400 configurations add 1.0, and a 1% closed-loop contact fraction adds 0.1.

| Workbook component | Definition |
|---|---|
| Time | 100 T, with closed-loop execution time T in seconds, including the terminal hold |
| Smoothness | 1 × ∫(a² + v²ω²) dt + 1 × ∫φ² dt + 5 × number of direction changes |
| Open-loop collision | **100 p** |
| Closed-loop collision | **10 q** |
| Start pose | 100000 × [(Δx / 0.01 m)² + (Δy / 0.01 m)² + (Δθ / 1°)²] at the open-loop start |
| Goal pose | The same penalty at the open-loop goal |
| Tracking | 10000 × (A + G) × (1 + 10000 r²) |

The smoothness integrals use executed acceleration a, speed v, steering rate ω and steering angle φ. Changes of speed sign are counted after discarding samples with |v| below 0.01 m/s. Planning wall time is reported separately from maneuver duration.

A is the sum of absolute triangle areas for the strips joining corresponding planned and executed positions. G is the time mean of squared position discrepancy plus squared wrapped heading discrepancy scaled by 2.8 m/rad before squaring. The last executed pose is projected onto the planned trace using that same squared pose distance. The latest closest sample determines the remaining fraction r of planned mileage. This continuous tracking term accounts for incomplete execution. There is no separate closed-loop goal test.

Each trial record provides both contact counts and denominators, both integrals, the direction-change count, boundary errors in metres and radians, A, G and r. The [verification script](../verify_release.py) recomputes all seven terms from those quantities. Relative loss uses the minimum valid total cost for the same case across all 43 planners and all prescribed trials. The [workbook](../results/CommonParking.xlsx) reports this reference together with its planner and trial. Cases [02](../README.md#case-02) and [09](../README.md#case-09) include contact in their lowest-cost runs. Both case tables also give the lowest cost with no contact detected by either check.

## Closed-loop goal region

The [goal diagnostic](goal_visit.py) checks every integrated frame against the prescribed target. The position region is a box extending 0.05 m in either direction along each world coordinate. The pose region also requires an absolute wrapped heading error of at most 1° at the same instant. This geometric diagnostic has no speed condition.

For each valid execution, [goal_visits.json](../results/goal_visits.json) records whether the vehicle ever entered each region, the first pose-entry time in seconds (null if never reached), final signed x and y errors in metres, final absolute heading error in degrees and the final pose test. Match records using the planner, case ID and trial. The [evaluation command](evaluate.py) returns these same quantities in `goal_visit` for fresh assessments and archived command replays. They provide evidence of completion without an additional term in J or a change to the original success flag.
