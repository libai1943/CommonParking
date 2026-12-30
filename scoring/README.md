# Scoring a parking attempt

[Evaluation code](local_tracking.py) · [Gear segmentation and projection](gear_segments.py) · [Nonlinear controller](segment_nmpc.c) · [Vehicle footprint test](scene_geometry.py) · [Aggregation](aggregate.py)

The per-trial ledger retains the planner's native status and code. Its message digest binds each row to the full message in the local raw JSON. The [native flag ledger](../results/solver_flags.json) exposes the numerical flags that are present for a call, the retained solver status, planner decision and final admission. A missing field indicates that the planner did not provide that diagnostic. Solver diagnostics distinguish CPU limits, wall-clock limits, iteration limits and numerical errors. Logging a time-limit option alone never marks an attempt as timed out. The stage times give wall-clock elapsed time independently of these codes.

## From a call to a score

1. **Admit the submitted motion.** The open-loop checks return a Boolean decision. Every call contributes to the success denominator and mean planning time. Rejected calls end here, with no execution trace, cost or loss.
2. **Simulate the admitted motion.** Nonlinear model predictive control (NMPC) computes bounded controls. A bicycle model applies them in simulation, carrying the actual pose and front-wheel angle from one direction to the next. The result is a time-stamped execution trace.
3. **Screen the execution.** Check all simulated frames. If the vehicle touches an obstacle even once, keep the open-loop success and planning time and withhold the execution score. A contact-free drive is scored for duration, control effort, final pose and tracking.

[Admission](#admission-and-clocks) · [Direction and progress](#gear-by-gear-feedback) · [NMPC and braking](#prediction-and-physical-execution) · [Cost](#executed-score-and-aggregation) · [Ranking](#ranking-and-coverage) · [Reproduction](#reproduce-an-execution)

## Admission and clocks

A planner must return a complete motion within each applicable stage deadline, report native success and pass the shared open-loop checks. The [exporter](ExportSceneReferences.m) preserves the native status alongside the final admission decision. A successful intermediate solve cannot reverse a planner rejection. A rejected attempt still contributes its elapsed planning time and counts in the denominator. It has no quality score.

* The first submitted pose and the timed reference start at the task pose. The timed reference also starts with zero speed and straight wheels. The tolerance for each initial quantity is 10⁻⁶ in the corresponding SI units. The final reference speed is within 0.01 m/s of rest. Each final coordinate must be within 5 cm of the goal and the shortest heading error within 1°. The final steering angle can take any admissible value.
* Timestamps increase strictly. Finite states and inputs, actuator bounds, adjacent-pose continuity, translational speed over short windows and the rest-to-rest distance envelope are checked. A moving task requires signed speed samples. The submitted collision mesh must agree with the reference by time or by normalized mileage. [Mesh extraction](submission.py) uses 400 equally timed configurations for numerical optimization. Other submissions retain their own discrete poses. Contact at any submitted pose excludes that plan.
* Only a geometric path needs a clock. Its forward and reverse runs receive separate acceleration-limited speed profiles. Direction changes require rest. A curvature jump within one run can change the geometric steering reference without inserting a stop. The chassis always obeys the steering-rate bound. A timed reference retains its clock, including explicit steering at rest.
* Planning wall time includes the solver and all task-specific initialization. Each charged interval is counted once. A single-stage call has 100 s. In a two-stage call, task-specific initialization and the downstream solver each have 100 s. For example, 75 s of search followed by 80 s of refinement is allowed. The charged time is 155 s. Each invocation performs its own task-dependent computation, including any applicable search and swept-body check. Compilation and feedback simulation are excluded from planning time.

### Limits of the sample checks

Admission bounds recorded samples and their increments. It does not certify that a continuous bicycle trajectory can pass through every recorded state at its assigned time. The following checks use the submitted states directly. They leave the tracking reference and scores unchanged.

| Archived trial | Check on the reference | Tracked execution |
|---|---|---|
| TDR_OBCA, task 8 | All 400 poses clear. At 19.953733 s, linear pose interpolation between samples 335 and 336 overlaps obstacle 5. | Zero contact frames |
| TDR_OBCA, task 11 | All 400 poses clear. At 2.460557 s, interpolation between samples 43 and 44 overlaps obstacle 4. | Zero contact frames |
| LIOM, task 7 | Samples 239 and 240 are 49.17 mm apart. With their two recorded speeds and an acceleration bound of 1.001 m/s², the maximum travel is 33.77 mm. | Zero contact frames |

The first two checks concern the reference geometry. The third assumes exact endpoint velocities. The common controller can deviate from the reference. These selected examples illustrate what the tests establish and give no estimate of the prevalence of such differences. From the repository root, run `python tests/check_reference_witnesses.py` against the public MAT archives.

For a larger set of examples, supply the `receipts/references` directory from a full archive replay using `--references PATH --examples`. The script checks 17 examples of reference overlap (four at timed reference samples and thirteen between samples) and 18 examples of displacement exceeding a two-speed acceleration bound by more than 2 mm. One record appears in both lists. These are selected examples from the published archive. They do not reconstruct motion from interpolated control signals.

## Gear-by-gear feedback

**Path directions.** Each native `gear` entry gives the direction (+1 or −1) of one path edge. Consecutive edges of the same sign form a run. The first pose, every sign change and the last pose give the one-based breakpoints. The [schedule builder](gear_segments.py) checks any supplied `cusp_indices` against them and stores `leg_signs`, `native_cusp_indices` and `native_cusp_poses`. A separately sampled collision mesh leaves these breakpoints unchanged. The timed speed signs, after ignoring magnitudes up to 10⁻¹⁰ m/s, must reproduce the entire native sequence. Timed breakpoints must match the submitted poses within 5 cm in planar distance and 1° in wrapped heading.

**Trajectory directions.** For a timed trajectory, runs follow the signs of its supplied speeds after treating magnitudes up to 10⁻⁸ m/s as numerical zero. For both inputs a reversal occurs at the first zero-speed sample between opposite signs. With adjacent opposite signs, the evaluator locates the zero crossing by linear interpolation on the supplied clock. Steering at rest after that instant belongs to the outgoing run. The vehicle departs with zero speed and straight wheels. At a reversal the next run begins at the actual stopped pose and steering angle.

**One matched reference time.** Within a run, the matched reference time p determines the next feedback window, the remaining reference time for the terminal solve and the correspondence used for scoring. After a rolling command of duration h, project the simulated pose onto the reference polyline over [p, min(b, p + 2h)], where b ends the run. The projection minimizes Δx² + Δy² + 3 wrap(Δθ)² using metres and radians, with unwrapped reference headings. The earliest minimizer wins. Projection stops at the beginning of a scheduled pause. Within that pause the match advances by up to h, bounded by the pause and run ends.

**Resolving a stalled match.** If the rolling projection advances by less than 0.2h, test the reference one tick ahead, capped at the next pause and run end. The match can advance to this later point if either of the following holds.

* The reference changes by at most 2 mm in planar distance and 0.001 rad in heading over the tick.
* The simulated rear axle has reached or passed that point along its direction of travel. The test projects the offset onto the reference heading and multiplies by the run sign.

**Releasing a fixed point.** A rolling solution can repeatedly postpone motion beyond the first control block. If neither condition above applies, the tracker checks for a simulated speed magnitude at most 10⁻⁴ m/s and a projected time advance at most 0.001h. When both hold, it moves the matched reference time ahead by at most one tick, bounded by the next pause and the run end. The simulated state stays unchanged. Each `fixed_point_releases` entry records the matched time before and after the adjustment and the signed chassis speed. Tracking continues from that state.

During the committed terminal sequence, h for matching equals one twentieth of the remaining reference interval measured at entry. Projection then serves only to score execution. The one-tick correction is confined to the rolling phase. Between successive command boundaries, the matched reference time varies linearly over the simulated frames.

## Prediction and physical execution

**Moving window.** Every 0.1 s the controller solves a 2 s nonlinear tracking problem and applies the first 0.1 s. Each horizon has **2,000 shooting intervals and 2,001 state knots**. The 20 successive blocks each hold one acceleration and steering-rate pair constant for 100 intervals. Every 1 ms state contributes to the tracking objective. A block uses the mean of its 100 post-step squared state errors with weights 1,000, 1,000, 500, 50 and 10 for x, y, heading, signed speed and front-wheel angle. Each block also charges 0.0001 times squared control magnitude and 0.0001 times squared control change. The final state contributes an additional ten times its weighted squared error. The internal tracking objective is separate from the published evaluation score.

**Bounds.** A forward run has 0 ≤ v ≤ 2.5 m/s and a reverse run has −2.5 ≤ v ≤ 0 m/s. Both permit rest. Acceleration, steering angle and steering rate satisfy |a| ≤ 1 m/s², |φ| ≤ 0.7 rad and |dφ/dt| ≤ 0.5 rad/s. Block input bounds enforce these limits along the entire piecewise-linear speed and steering profiles. The chassis checks and bounds signed speed at every integration frame. Only applied feedback commands drive the simulated vehicle, using fourth-order Runge–Kutta steps no longer than 1 ms. The resulting state enters the next feedback solve. Obstacles enter the evaluation through footprint tests.

**One terminal maneuver per run.** When at most 2 s remain between the projected time and the current run end, the controller checks whether |v|/a_max ≤ 2 s. If necessary it first brakes at the physical limit over rolling updates. It then selects a duration T_f in [max(0.001 s, |v|/a_max), 2 s]. All 2,000 prediction intervals scale to T_f/2,000. The remaining timed reference is sampled proportionally across the normalized horizon. The controller adds T_f in seconds to the tracking objective. The bound |v_next| ≤ a_max × remaining time after that block makes the last speed exactly zero. Target position, heading and steering are soft terms, with the supplied terminal wheel angle as target. All 20 controls of the selected solution execute in sequence with no intervening solve or padded waiting. The next direction starts at the actual stopped state, including its steering angle. A position error at a stop therefore carries over into the next maneuver.

**Numerical solution.** The [C implementation](segment_nmpc.c) uses nonlinear single shooting and box-constrained iterative LQR. A shifted control sequence initializes the next window. A fresh leg or trial duration uses differences of sampled reference speed and steering. The backward pass uses an RK4 block Jacobian and projects the fine-grid residuals onto the two endpoint variations. The line search evaluates the nonlinear bicycle model at every fine step using midpoint integration. Rolling windows use up to six sweeps. The terminal solver tests five equally spaced durations and the clipped remaining reference time, then brackets the best candidate with its neighbors. Golden-section refinement uses up to 15 iterations or a 0.001 s bracket width. Each trial duration receives up to twelve sweeps. The solver returns the lowest objective observed. These finite iterations provide a numerical approximation.

**Trace fields.** `schedule_source` records `native_path` or `signed_trajectory`. `segment_count` counts scheduled runs. Each `terminal_solves` row stores the run index, elapsed time at entry, matched time, remaining reference time, minimum physical braking time and chosen duration. Each `segment_stops` row gives the run index, direction, stop time, final matched time, actual speed, steering, position gap and absolute heading gap. If elapsed time on a run exceeds max(12 s, four times its reference duration plus 5 s) before the terminal solve, the watchdog initiates bounded braking and records `progress_stalled`. An early stop retains its actual pose. If contact-free, it is scored using the final errors and remaining distance.

## Which clock measures what

| Quantity | Clock and aggregation |
|---|---|
| Planning time | Elapsed host time for the solver plus the applicable case-specific preparation, charged exactly once per call. The mean includes failed calls and their measured overruns. Each applicable stage has its own 100 s limit. |
| Reference time | Time on the submitted trajectory or the speed profile assigned to a path. This clock supplies the next tracking targets. |
| Execution time T | Time accumulated by the simulated chassis, including steering at rest, through the last physical stop. This duration enters J. |
| Evaluator runtime | Wall time spent computing the feedback commands and evaluating the trace. This is diagnostic information. It contributes to neither planning time nor J. |

The planning clock includes time spent waiting for CPU or memory resources inside the timed interval. A deterministic planner has a single observation per case. Its observed time can vary across invocations even if it returns the same plan. Workload, CPU frequency, processor scheduling and memory contention can change elapsed time. The 30 calls for a randomized planner use distinct seeds and may also follow different search paths. [Timing protocol and run conditions](../README.md#timing-and-repeatability)

## Executed score and aggregation

After simulation, the footprint test includes the first and last frames and every intermediate chassis step. Touching an obstacle in even one frame excludes the whole execution. The evaluator retains commands and contact counts for diagnosis. It assigns no partial score up to contact and no score to later motion.

| Open-loop decision | Execution | `success` | `scored` | Quality fields |
|---|---|---|---|---|
| Reject | No simulation | false | false | Absent |
| Admit | Contact | true | false | Absent |
| Admit | Contact-free | true | true | T, five cost terms, J, and loss after comparison |

Every attempt contributes its planning time. For a scored run the endpoint errors enter continuously, including errors inside the open-loop pose tolerance.

* **Elapsed time** contributes 100 T with T in seconds from the first simulated state through the physical stop.
* **Smoothness** contributes the time integral of a² + v²(dφ/dt)² + φ² plus 5N. The cost counter N (`gear_changes`) counts changes in the signs of executed speeds after retaining samples with |v| ≥ 0.01 m/s. The separate diagnostic `executed_reversals` counts changes at |v| > 10⁻¹⁰ m/s. A short reversal can therefore appear in the executed trace and contribute no switch charge. The native direction schedule controls which runs are tracked. The terminal solve enforces a stop and treats the target pose as a soft objective. A directed run can end with zero travel if the controls keep the vehicle at rest. The pose error remains in the tracking and terminal costs.
* **Final position** contributes 10,000 (|Δx| + |Δy|) in metres at the last simulated state.
* **Final heading** contributes 10,000 |wrap(Δθ)| in radians at that state.
* **Tracking** contributes 10,000 (A + G) (1 + 10,000 r²). A sums unsigned triangle areas between corresponding reference and executed segments. G is the time mean of Δx² + Δy² + (2.8 wrap(Δθ))². Here r is the untraveled fraction of reference mileage at the last match.

The total J is the sum of these five contributions. The controller's prediction objective guides the simulated drive. The evaluator computes J only after screening the full drive.

The remaining-distance fraction uses the last match on the reference. It does not accumulate distance left unmatched at earlier reversals. The controller carries the actual stopped vehicle state into the next run.

The [direction audit](../results/direction_audit.json) counts physical reversals over all simulated runs in `executed_reversals`. For the same set of scored runs, compare `executed_reversals_scored` with `charged_reversals`. The two counters use different speed thresholds.

**Reading the tracking cost.** If the vehicle stops with 1% of the reference distance left, the factor 1 + 10,000 r² doubles the tracking term for the same A and G. At 2% it multiplies that term by five. The [trial ledger](../results/trials400.json) lists the measured gaps, remaining fraction and cost components for each scored execution.

## Ranking and coverage

For each case, R is the minimum J over all individual scored executions in the [registered planner set](../protocol/evaluated_methods.json). The [aggregator](aggregate.py) computes the percentage loss for each scored repetition before taking any averages.

**Loss (%) = 100 × (J − R) / R.**

A zero indicates an execution at the case reference. If a method has no scored execution for a task, its quality cells show dashes. If no planner scores on a task, that task has no reference.

* **Each case.** Average T, J and the individual losses over the planner's scored trials. The best individual reference can come from a planner whose other trials have higher costs.
* **Overall.** Each case with at least one scored trial contributes one equally weighted mean for T, J and loss. A method with losses of 4% and 10% on two scored tasks averages 7%, even if it has 30 scored calls on one and only one on the other. The Cases column shows the breadth of that average. Success and planning time always use the full set of calls.
* **Order.** All thirteen tables sort by unrounded mean loss, lowest first. Ties use higher success, then shorter mean planning time, then the planner identifier in ascending order. Entries without an execution score follow scored entries. The lowest mean loss in each table is bold.

[Overall table](../README.md#overall-results) · [Case tables](../README.md#results-by-case) · [Workbook](../results/CommonParking.xlsx) · [Trial records](../results/trials400.json)

## Reproduce an execution

Run these commands at the repository root with Python 3.12, NumPy and SciPy. Recorded commands suffice for replay. To solve the feedback problems again, build the shared library once with clang, GCC or Zig. The build script accepts an explicit compiler path through --cc. A Python installation of ziglang also works.

~~~sh
python verify_release.py --replay
python scoring/build_nmpc.py
python scoring/test_segmented.py
python scoring/evaluate.py results/examples/HA_CG_01_01.mat --retrack
~~~

For a fresh MATLAB receipt, run `python scoring/evaluate.py receipt.json --archive replay.mat`. Keep the native planner output and timed reference together. The native output identifies each path's direction changes and supplies the collision poses. The archive contains the timed reference, its path schedule when applicable, the submitted poses, the case and the applied commands. A custom build can be selected with `COMMONPARKING_NMPC_LIB`.

Each command row stores the elapsed time before application, acceleration, steering rate, applied duration, matched reference times before and after the command, zero-based run index and mode. Mode 0 denotes rolling control, 1 the terminal sequence, 2 braking to enter the feasible stopping interval and 3 a watchdog stop. Replay checks these clocks, the active run, the pose match and the actuator bounds while simulating the chassis.

## Fresh campaign

Use [RunCampaign](../RunCampaign.m) to generate a native MAT/JSON pair per registered call. The runner binds the trial seed, case ID and source fingerprints to the raw record. Keep the run directory separate from the checkout. The contact-free score and relative loss are computed only after screening and simulation.

In MATLAB, with the repository root on the path, run

~~~matlab
SetupCommonParking();
addpath('scoring');
ExportFreshReceipts(fullfile(folder,'native'),fullfile(folder,'receipts'));
~~~

The exporter reads the submitted output directly, builds one timed reference for each admissible candidate, and records hashes of the native MAT, native metadata and reference. Identical trajectories in different calls still receive separate exports. A stopped export can resume only against matching per-call files. In the same environment used to build the NMPC library, run

~~~sh
python scoring/test_fresh.py
python scoring/fresh_batch.py --native RUN/native --receipts RUN/receipts --out RUN/evaluated
~~~

Replace RUN with the campaign directory. Each admitted motion gets a fresh NMPC solve and an archive of the applied commands, including runs with closed-loop contact. A checkpoint is committed only after the per-call outputs are written. Repeating the command verifies completed checkpoints and continues unfinished calls. Use an empty output directory to force a new simulation. A changed input, runtime, controller binary or configuration requires a separate campaign. Input errors and conversion errors stop the run rather than becoming a planner failure.

For a matched subset, add --partial. Partial runs write progress and per-trial records only. The full run checks the trial registry and seed schedule before calculating task minima, relative losses and the summary. The complete.json receipt binds the output hashes to the evaluation configuration. The source versions, physical cases and controller settings used for a run are identified in evaluation.json.
