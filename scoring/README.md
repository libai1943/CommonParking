# Scoring a parking attempt

[Evaluation code](local_tracking.py) · [Gear segmentation and projection](gear_segments.py) · [Nonlinear controller](segment_nmpc.c) · [Vehicle footprint test](scene_geometry.py) · [Aggregation](aggregate.py)

## Reproduce an execution

Run these commands at the repository root with Python 3.10 or later, NumPy and SciPy. Recorded commands suffice for replay. To solve the feedback problems again, build the shared library once with clang, GCC or Zig. The build script accepts an explicit compiler path through --cc. A Python installation of ziglang also works.

~~~sh
python verify_release.py --replay
python scoring/build_nmpc.py
python scoring/test_segmented.py
python scoring/evaluate.py results/examples/H_OBCA_01_01.mat --retrack
~~~

For a fresh MATLAB receipt, run `python scoring/evaluate.py receipt.json --archive replay.mat`. Keep the native planner output and timed reference together. The native output identifies each path's direction changes and supplies the collision poses. The archive contains the timed reference, its path schedule when applicable, the submitted poses, the case and the applied commands. A custom build can be selected with `COMMONPARKING_NMPC_LIB`.

Each command row stores the elapsed time before application, acceleration, steering rate, applied duration, matched reference times before and after the command, zero-based run index and mode. Mode 0 denotes rolling control, 1 the terminal sequence, 2 braking to enter the feasible stopping interval and 3 a watchdog stop. Replay checks these clocks, the active run, the pose match and the actuator bounds while simulating the chassis.

## Admission and clocks

An attempt counts toward planning success when a plan is returned within the 100 s solver-stage budget, the underlying solver meets its termination criterion, and the open-loop output passes the common checks. The [exporter](ExportSceneReferences.m) retains the planner wrapper status (native_success) separately from the benchmark decision (success). [Solver records](../results/solver_flags.json) document cases where the wrapper includes a supplementary diagnostic. A rejected attempt contributes its planning time and has no execution score.

* The first submitted pose and the timed reference start at the task pose. The timed reference also starts with zero speed and straight wheels. The tolerance for each initial quantity is 10⁻⁶ in the corresponding SI units. The final reference speed is within 0.01 m/s of rest. Each final coordinate must be within 5 cm of the goal and the shortest heading error within 1°. The final steering angle can take any admissible value.
* Timestamps increase strictly. Finite states and inputs, actuator bounds, adjacent-pose continuity, translational speed over short windows and the rest-to-rest distance envelope are checked. A moving task requires signed speed samples. The submitted collision mesh must agree with the reference by time or by normalized mileage. [Mesh extraction](submission.py) uses 400 equally timed configurations for numerical optimization. Other submissions retain their own discrete poses. Contact at any submitted pose excludes that plan.
* Only a geometric path needs a clock. Its forward and reverse runs receive separate acceleration-limited speed profiles. Direction changes require rest. A curvature jump within one run can change the geometric steering reference without inserting a stop. The chassis always obeys the steering-rate bound. A timed reference retains its clock, including explicit steering at rest.
* Planning time is solver_stage_s + seed_search_s + guidance_s. Task-dependent search, swept-body verification and guidance preparation are charged once per invocation, even for cached inputs. [Timing inventory](../protocol/timing.json) and [input costs](../protocol/shared_search.json) identify the charges. Generic training, compilation and the evaluator's wall time are separate. Planning and execution times are reported independently.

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

**Trace fields.** `schedule_source` records `native_path` or `signed_trajectory`. `segment_count` counts scheduled runs. Each `terminal_solves` row stores the run index, elapsed time at entry, matched time, remaining reference time, minimum physical braking time and chosen duration. Each `segment_stops` row gives the run index, direction, stop time, final matched time, actual speed, steering, position gap and absolute heading gap. If elapsed time on a run exceeds max(12 s, four times its reference duration plus 5 s) before the terminal solve, the watchdog initiates bounded braking and records `progress_stalled`. Elapsed time and actual errors still enter the score.

## Executed score and aggregation

* **Elapsed time** contributes 100 T with T in seconds from the first simulated state through the physical stop.
* **Smoothness** contributes the time integral of a² + v²(dφ/dt)² + φ² plus 5N. The cost counter N (`gear_changes`) counts changes in the signs of executed speeds after retaining samples with |v| ≥ 0.01 m/s. The separate diagnostic `executed_reversals` counts changes at |v| > 10⁻¹⁰ m/s. A short reversal can therefore appear in the executed trace and contribute no switch charge. The native direction schedule controls which runs are tracked. The terminal solve enforces a stop and treats the target pose as a soft objective. A directed run can end with zero travel if the controls keep the vehicle at rest. The pose error remains in the tracking and terminal costs.
* **Contact** contributes 10,000 if any executed footprint touches an obstacle plus 1,000 times the fraction of executed frames in contact. Each frame uses the physical vehicle rectangle.
* **Final position** contributes 10,000 (|Δx| + |Δy|) in metres at the last simulated state.
* **Final heading** contributes 10,000 |wrap(Δθ)| in radians at that state.
* **Tracking** contributes 10,000 (A + G) (1 + 10,000 r²). A sums unsigned triangle areas between corresponding reference and executed segments. G is the time mean of Δx² + Δy² + (2.8 wrap(Δθ))². Here r is the untraveled fraction of reference mileage at the last match.

The total J is the sum of these six contributions. For each task R is the minimum J among admitted executions across all 43 planners with zero contact and no interruption. For contact charge C the reported loss in percent is 100 [max(0, J − C − R) + C] / R. Each method averages admitted trials within a task, then weights the available tasks equally. Planning success and mean planning time use every invocation. The [workbook](../results/CommonParking.xlsx) and [trial records](../results/trials400.json) retain the separate outcomes.
