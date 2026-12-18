# CommonParking

**43 planners · 12 parking tasks · 5,736 timed attempts**

[Scenes](#parking-scenes) · [Evaluator](#evaluator) · [Cost](#cost-of-an-accepted-plan) · [Timing](#timing-and-repeatability) · [12 case tables](#results-by-case) · [Overall results](#overall-results) · [Methods and publications](#methods-and-publications) · [Adaptations](#implementation-adaptations) · [Run and verify](#run-and-verify) · [Download Excel](results/CommonParking.xlsx?raw=true)

CommonParking tests 43 planners on the same twelve static parking tasks. **Success** measures whether the planner returned an admissible open-loop solution. **Cost and loss** measure how the vehicle drove when a common controller tracked that solution. **Planning time** is reported separately for every attempt.

## Parking scenes

![The twelve parking scenes in survey Figure 9, with gray obstacles, a green starting vehicle, a red goal and blue planned footprints.](figures/survey-fig9.png)

**Survey Fig. 9.** Read left to right, then top to bottom. Gray polygons are obstacles. Green and red arrows show the initial and target headings. The blue line traces the rear-axle midpoint. Translucent rectangles show the physical vehicle about every 0.8 m along an open-loop path produced by hybrid A\* search and conjugate-gradient smoothing (HA&#42;+CG).

The [survey figure (PDF)](figures/survey-fig9.pdf) and the [case tables](#results-by-case) use the same HA&#42;+CG trial on each map. Each case plot pairs its footprints with the reference and tracked speeds.

Choose a task to see its map, maneuver and all 43 results. The [case catalog](cases/CaseCatalog.csv) lists the exact poses and scenario sources.

|01–04|05–08|09–12|
|---|---|---|
|[01 · Open slot](#case-01)|[05 · Four-car pocket](#case-05)|[09 · Pillar choice](#case-09)|
|[02 · Compact slot](#case-02)|[06 · Twin pillars](#case-06)|[10 · Wall-side bay](#case-10)|
|[03 · Skewed neighbors](#case-03)|[07 · End bay](#case-07)|[11 · Tandem carport](#case-11)|
|[04 · Angled bay](#case-04)|[08 · Post enclosure](#case-08)|[12 · Offset doorway](#case-12)|

## Evaluator

The evaluator admits a plan, simulates its execution and scores the resulting drive. The [evaluator guide](scoring/README.md) gives the equations, controller settings, stopping rules and replay commands.

| Stage | What the evaluator does | What enters the results |
|---|---|---|
| 1 · Open-loop admission | Inspect the planner output, vehicle limits, endpoint poses and submitted footprints. | Every call contributes to success and planning time. A rejection ends evaluation for that call. |
| 2 · Closed-loop simulation | Follow an accepted reference with nonlinear model predictive control (NMPC) on a common bicycle model. | Record the simulated motion, applied controls and stops. |
| 3 · Execution scoring | Measure the simulated motion against the reference, goal and obstacles. | Each accepted call receives a cost J and a loss. Closed-loop contact adds cost and leaves admission unchanged. |

### What counts as a solution

**Success = admitted calls ÷ all calls.** Each deterministic planner runs once per task. Each randomized planner runs 30 times per task with recorded seeds. Missing, late and invalid outputs count as unsuccessful calls. Rejected calls have no execution time, cost or loss.

1. **Finish the solver stage1. **Finish the solver stage within 100 s.** The planner must report a complete result that meets the applicable solver termination or progress criterion. A candidate left in memory after a failed solve cannot qualify on that basis alone. The [output adapter](scoring/ExportSceneReferences.m) reads the underlying solver flag when a wrapper combines convergence with a separate quality test. The trial record preserves the wrapper status and the benchmark decision. [Solver flags and dense diagnostics](results/solver_flags.json) record the underlying status when a wrapper also applies a separate quality test.
2. **Connect the prescribed poses.** The submitted start pose and the timed reference must match the task start within 10⁻⁶ in metres and radians, with starting speed within 10⁻⁶ m/s of zero. At the open-loop goal the absolute error must be at most 5 cm in each coordinate and at most 1° in wrapped heading. The final speed must be within 0.01 m/s of rest. The [validity checks](scoring/local_tracking.py) reject malformed samples, disconnected segments, impossible travel times and motion limits exceeded beyond the common numerical tolerance of 0.001 in each quantity’s SI units. The initial state has the stricter tolerances given here.
3. **Check the start and the submitted footprints.** The timed reference must start with the front wheels straight (numerical tolerance 10⁻⁶ rad). Any contact at a submitted configuration disqualifies the plan. A rejected trial contributes its planning time and receives no execution cost or loss.

The vehicle has a 2.8 m wheelbase, 0.96 m front overhang, 0.929 m rear overhang and 1.942 m width. Speed is bounded by 2.5 m/s in either direction, acceleration by 1 m/s², steering angle by 0.7 rad and steering rate by 0.5 rad/s. Planners receive a 1 cm allowance on each side. Both collision tests use the uninflated physical rectangle.

### Which configurations are checked

| Stage | Samples and interpretation |
|---|---|
| Open loop · p | For a numerical optimizer, test the 400 collision configurations on its equally spaced time mesh, including both endpoints. For every other output, test the original discrete path or trajectory poses. Divide the number of poses in contact by the number checked. Extra interpolation points do not enter this count. |
| Tracking reference | A trajectory keeps its native timing. A path receives a speed profile, with a stop at each change of direction. |
| Execution time T | Elapsed simulation time through the final stop, including steering at rest and braking. |
| Closed loop · q | The simulated bicycle advances in steps of at most 1 ms during both feedback updates and the final stopping sequence. The contact fraction q counts executed frames in contact divided by all executed frames, including the first and last. |
| Contact | The [separating-axis test](scoring/scene_geometry.py) checks each vehicle rectangle against the obstacle polygons. Touching counts as contact. A sample touching two obstacles counts once. Both p and q lie between zero and one. |

Only the submitted configurations enter the open-loop check. The execution check covers the entire simulated motion.

### Timing a path

The [reference builder](evaluation/+cpe/MakeReference.m) groups a [sequence of circular arcs](evaluation/+cpe/CircularPathClock.m) into uninterrupted forward and reverse runs. Each run receives a minimum-time, rest-to-rest longitudinal speed profile under its speed, acceleration and braking limits. A change of curvature in the same direction can change the geometric steering target immediately while the vehicle keeps moving. The actual steering rate remains bounded. The clock includes steering at departure and at reversals when needed. The front wheels may keep their final angle.

[Native curvature](scoring/evaluation_timing/+parking/CurvatureTiming.m), [sampled paths](scoring/evaluation_timing/+parking/SampledCurvatureTiming.m) and [HA&#42;+CG paths](planners/HA_CG/+hacg/Profile.m) retain their geometry-specific speed limits. The [shared search seed](+cp/GearRunTiming.m) is an internal initialization. Its steering follows the search arcs. A planner that requires a finite-rate lift constructs it within its solver stage.

### Tracking and early stops

The evaluator first produces a simulated trajectory for each accepted plan. The [NMPC model and solver](scoring/README.md#prediction-and-physical-execution) determine the bounded controls. A separate [chassis simulation](scoring/local_tracking.py) applies those controls and records the actual state at intervals of at most 1 ms. The execution score uses this recorded trace.

The [segment manager](scoring/gear_segments.py) follows one forward or reverse run at a time. A path supplies a signed `gear` for each edge. Changes of sign define the runs and must agree with any `cusp_indices`. The timed speed signs must reproduce the native sequence. A trajectory supplies its own signed speed, with magnitudes up to 10⁻⁸ m/s treated as numerical zero. The vehicle departs from rest with straight front wheels. Its speed must have the sign of the active run or be zero.

**Matching.** Within the active run, the pose match minimizes Δx² + Δy² + 3 wrap(Δθ)² over the next two update periods, using metres and radians. The [nonlinear controller](scoring/segment_nmpc.c) tracks x, y, heading, signed speed and front-wheel angle at every prediction step. A single matched time on the active run sets the feedback window, triggers the terminal solve and pairs poses for scoring. Local projection advances monotonically. If the match stalls near a nearly stationary reference or the vehicle has already passed the next target, the [matching rule](scoring/README.md#gear-by-gear-feedback) permits a one-tick advance. If neither condition holds, the tracker can also advance the matched time by a single tick when chassis speed magnitude is at most 10⁻⁴ m/s and the projection advances by at most 0.1% of the update period. This adjustment stops at a pause or reversal, preserves the vehicle state and is recorded in `fixed_point_releases`.

**Approach.** While more than 2 s remain on the matched reference clock of the current run, the controller predicts 2,000 steps of 1 ms. It holds each acceleration and steering-rate pair for 100 steps, giving 20 control blocks. The simulator applies the first 0.1 s, updates the matched progress and solves again.

**Stop and reverse.** Once at most 2 s remain, the controller checks whether the vehicle can stop in 2 s. If necessary, it first brakes at the physical limit. The terminal solve selects a duration and 20 control blocks, then executes the entire sequence once. The endpoint pose and steering are soft targets. The terminal duration is at most 2 s and enters the controller objective in seconds. All 2,000 prediction steps scale with it. During this sequence the pose match serves only to score execution. An additional terminal term uses ten times the five tracking weights. Final speed must be zero. The next run starts at the actual stopped pose and steering angle. The front wheels may finish at a nonzero angle.

**Stalled** counts executions marked `progress_stalled`. The watchdog commands a stop if elapsed time in the current run exceeds max(12 s, 4 × its reference duration + 5 s) before the terminal solve. The score uses the actual final pose. Early stops retain the original open-loop success classification and contribute to all execution averages. They cannot set a case reference.

### Cost of an accepted plan

**J = 100T + Smooth + Contact cost + Final XY + Final yaw + Track**. Open-loop checks decide eligibility. All six costs use the simulated execution, with position in metres and angles in radians. Planning time appears separately.

| Column | Contribution to J | Measurement |
|---|---|---|
| 100T | 100 × T | Elapsed closed-loop simulation time to rest, in seconds. |
| Smooth | 1 × ∫(a² + v²ω²) dt + 1 × ∫φ² dt + 5 × N | All terms use **closed-loop** motion. The symbols denote acceleration a, speed v, steering rate ω and steering angle φ. N (`gear_changes`) counts speed sign changes at magnitudes of at least 0.01 m/s. |
| Contact cost | C = 10,000 × 𝟙(q > 0) + 1,000 × q | Any executed contact incurs the step once. Additional frames increase the proportional term. |
| Final XY | 10,000 × (abs(Δx) + abs(Δy)) | Final coordinate errors relative to the task goal, evaluated at rest. |
| Final yaw | 10,000 × abs(wrap(Δθ)) | Shortest final heading error relative to the task goal. |
| Track | 10,000 × (A + G) × (1 + 10,000 r²) | Discrepancy over the recorded execution and a multiplier for the reference distance left to travel. |

**Direction counts.** The [trial records](results/trials400.json) report scheduled runs as `segment_count`. The diagnostic `executed_reversals` counts changes in speed sign after filtering numerical zeros up to 10⁻¹⁰ m/s. A short reversal can appear in the simulated motion and fall below the threshold used for N.

**Tracking.** Each simulated pose is paired with the reference at the matched progress in the active direction. Within each command, the evaluator interpolates the matched time between its two boundary values. A sums absolute triangle areas between corresponding path segments, so deviations on opposite sides cannot cancel. G is the time mean of squared position error plus (2.8 × wrapped heading error in radians)². The fraction r is the remaining reference distance beyond the last matched point divided by total reference distance.

**Examples.** One percent of executed frames in contact adds 10,010 points. A final offset of 1 mm in one coordinate adds 10 points. A heading error of 0.001 rad adds 10 points. The final pose has no tolerance band or pass/fail test.

**Reference and loss.** For each case, R is the lowest observed cost across all 43 planners among admitted runs with no contact and no early stop. Loss (%) = 100 × [max(0, J − C − R) + C] / R. The full charge C remains in the loss even if travel is fast. Compare loss together with contact counts, early stops and case coverage.

### Timing and repeatability

**Planning.** Each attempt records **planning_s = seed_search_s + guidance_s + solver_stage_s**. The 100 s limit applies to the solver stage. An anytime solver targets the earlier of 100 s or twice the first-solution time. A solver overrun counts as unsuccessful and its measured time remains in the mean. Generic training, compilation, worker startup, policy loading, simulation and scoring are outside this clock. HJBA uses up to eight workers. HOPE runs inference on the CPU.

The [timing inventory](protocol/timing.json) covers all 43 planners. The 22 search-dependent methods pay for a complete search and its swept-body certificate. HJBA pays for the reachable set and safe candidates computed from each map and its start and goal. A measured input is charged once on each use, including repeated trials and unsuccessful calls. No cost is divided by the number of trials. Task-specific work done inside the timed solver is already included. The [case records](protocol/shared_search.json) give the input costs in seconds.

|Case|HA&#42; search|Swept check|Search + check|HJBA guidance|
|:---:|---:|---:|---:|---:|
|01|1.06099|0.02703|1.08802|51.10128|
|02|14.85246|0.00587|14.85833|51.54611|
|03|0.15171|0.00359|0.15529|53.70228|
|04|0.08897|0.00191|0.09087|49.59153|
|05|0.52063|0.00515|0.52578|48.92558|
|06|6.60576|0.00224|6.60799|51.41701|
|07|0.05535|0.00164|0.05700|49.43951|
|08|0.36286|0.00210|0.36496|56.94461|
|09|23.04441|0.00201|23.04642|49.31955|
|10|15.76448|0.00231|15.76679|50.35756|
|11|0.71940|0.00284|0.72224|55.51995|
|12|12.12909|0.00331|12.13240|53.93116|

For example, the shared search for [case 09](#case-09) takes 23.046 s. Each dependent attempt carries that time once, even if its own solver finishes immediately. The combined planning time can exceed 100 s.

**Run conditions.** NeuralFieldParking builds its topology on the solver clock. HOPE times the map, reset, inference and conversion. The [method guide](protocol/README.md) records the inputs, settings and solver interfaces for each implementation. Planning time is elapsed wall time on the host. A deterministic planner can return the same plan in different elapsed times. Competing processes, memory bandwidth, CPU scheduling and processor frequency affect this measurement. Randomized runs also vary with the search or policy decisions induced by the seed. A deterministic entry has one timing observation per case.

**Execution.** Each admitted result reports **execution_s** through the last simulated vehicle state and **final_speed_mps** at rest. The reference clock guides tracking and can differ from elapsed simulation time. Only execution contributes to the duration term in the cost.

The seed is `261210000 + 100 × case_id + trial`, with indices starting at one. Some repeats coincide when a random refinement stage is never reached. Each implementation uses the same [settings](protocol/selected_settings.json) across all cases. These settings were adapted on the twelve cases. The figures and scores describe this benchmark and the recorded implementations.

[Scoring code](scoring/local_tracking.py) · [Tracker weights](scoring/tracker_settings.json) · [Reference construction](evaluation/+cpe/MakeReference.m) · [Aggregation code](scoring/aggregate.py) · [Protocol details](scoring/README.md)

## Results by case

**Ranking.** The twelve case tables and the [overall table](#overall-results) rank planners by unrounded mean **Loss %**, lowest first. Bold highlights the lowest mean loss in the table. Exact ties use higher success, then shorter mean planning time, then the planner identifier. A dash means no score. Unscored entries follow scored entries. [Ranking and coverage](scoring/README.md#ranking-and-coverage) gives an example.

**Reading a row.** Solved and Success count accepted plans over all calls. Plan s averages elapsed planning time over every call, including failures. Execution s, the six [cost components](#cost-of-an-accepted-plan), Mean cost and Loss % average accepted calls only. Open rejects counts calls rejected for contact at submitted poses. Contact runs counts accepted calls with simulated contact. Stalled counts early stops, which can overlap contact runs.

**Case reference.** The reference above each table is the lowest-cost individual execution with no contact or early stop. A randomized planner can supply that run and still have a positive mean loss. The [workbook](results/CommonParking.xlsx?raw=true) includes individual trials below each case table.

The footprints and signed speeds use **HA&#42;+CG, trial 1** throughout. The path length follows the submitted rear-axle polyline. The blue profile is the timed reference and the dashed orange profile is the simulated response.

[01](#case-01) · [02](#case-02) · [03](#case-03) · [04](#case-04) · [05](#case-05) · [06](#case-06) · [07](#case-07) · [08](#case-08) · [09](#case-09) · [10](#case-10) · [11](#case-11) · [12](#case-12)

### Case 01

**Parallel · open slot.** Two parked cars and a curb define a nominal 7.0 m parallel slot. The vehicle starts oblique to the curb.

![Case 01. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-01.png)

**Case reference cost 1,099.850** · HyperplaneOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Stalled|Contact cost|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|HyperplaneOCP|Numerical optimization|**0**|1,099.850|1/1|100.0%|24.531|10.651|1,065.102|24.661|0|0|0|0|1.955|3.899|4.233|
|SE2_NMPC|Numerical optimization|1.02|1,111.117|1/1|100.0%|26.354|10.567|1,056.675|26.455|0|0|0|0|6.717|4.825|16.446|
|IndirectOCP|Numerical optimization|2.55|1,127.903|1/1|100.0%|12.951|10.986|1,098.588|25.718|0|0|0|0|1.368|0.096|2.134|
|VPF|Numerical optimization|21.40|1,335.176|1/1|100.0%|18.055|12.489|1,248.913|21.504|0|0|0|0|10.376|7.615|46.768|
|AnytimePSRO|Numerical optimization|34.93|1,484.059|1/1|100.0%|4.731|11.238|1,123.806|24.939|0|0|0|0|19.110|36.943|279.261|
|TriangleArea|Numerical optimization|38.88|1,527.478|1/1|100.0%|5.480|11.047|1,104.706|26.592|0|0|0|0|63.720|38.310|294.151|
|STC|Numerical optimization|51.65|1,667.879|1/1|100.0%|4.033|11.410|1,141.024|26.233|0|0|0|0|56.615|68.188|375.819|
|Eta3|Numerical optimization|58.77|1,746.216|1/1|100.0%|16.156|17.195|1,719.482|24.547|0|0|0|0|0.117|0.354|1.717|
|DPGrid|Sampling and search|99.77|2,197.164|1/1|100.0%|30.403|20.543|2,054.343|26.248|0|0|0|0|9.296|25.380|81.896|
|TDR_OBCA|Numerical optimization|99.90|2,198.622|1/1|100.0%|7.474|17.463|1,746.283|27.650|0|0|0|0|18.300|111.314|295.076|
|TEB|Sampling and search|109.51|2,304.252|30/30|100.0%|19.141|22.728|2,272.810|26.800|0|0|0|0|0.941|0.030|3.671|
|HA&#42;+CG|Sampling and search|111.57|2,326.947|1/1|100.0%|2.594|22.955|2,295.470|27.307|0|0|0|0|1.001|0.188|2.981|
|LIOM|Numerical optimization|123.01|2,452.793|1/1|100.0%|6.151|23.080|2,307.965|25.983|0|0|0|0|37.812|6.376|74.658|
|SLiFS|Numerical optimization|148.51|2,733.201|1/1|100.0%|24.977|26.367|2,636.719|20.015|0|0|0|0|6.101|0.637|69.729|
|KinoDeform|Numerical optimization|197.06|3,267.200|29/30|96.7%|3.979|32.078|3,207.761|58.177|0|0|0|0|0.608|0.173|0.481|
|BiRRT_HC|Geometric|201.47|3,315.675|30/30|100.0%|0.064|32.394|3,239.412|54.094|0|0|0|0|3.119|1.270|17.780|
|BiRRT_HCR|Geometric|239.50|3,734.006|30/30|100.0%|0.137|36.734|3,673.386|49.237|0|0|0|0|2.379|0.306|8.699|
|CC_PRM|Geometric|267.01|4,036.560|30/30|100.0%|0.229|39.784|3,978.403|49.839|0|0|0|0|2.727|0.385|5.205|
|DL_IAPS_PJSO|Numerical optimization|273.56|4,108.568|1/1|100.0%|4.742|40.828|4,082.797|20.905|0|0|0|0|2.064|1.823|0.979|
|CPRM|Sampling and search|297.99|4,377.259|30/30|100.0%|17.764|36.806|3,680.649|40.652|0|0|0|0|86.330|119.451|450.178|
|FeedbackParking|Simulation-based|301.62|4,417.170|1/1|100.0%|4.201|42.900|4,289.982|53.282|0|0|0|0|31.170|23.873|18.863|
|RITP|Numerical optimization|308.72|4,495.344|1/1|100.0%|1.318|44.716|4,471.551|22.950|0|0|0|0|0.357|0.163|0.323|
|LamirauxSmooth|Geometric|683.65|8,618.950|30/30|100.0%|4.979|84.368|8,436.754|164.353|0|0|0|0|1.130|0.295|16.418|
|HOPE|Learning-based|788.70|9,774.372|30/30|100.0%|0.829|24.265|2,426.541|41.850|0|3|0|1,017.698|922.398|702.491|4,663.395|
|Sinusoid_RTR|Geometric|827.36|10,199.581|19/30|63.3%|2.863|99.404|9,940.409|203.136|0|0|0|0|2.832|1.448|51.756|
|TPCKC|Numerical optimization|923.38|11,255.682|1/1|100.0%|72.522|10.680|1,067.990|25.580|0|1|0|10,000.561|20.192|3.536|137.823|
|H_OBCA|Numerical optimization|928.48|11,311.698|1/1|100.0%|10.693|12.861|1,286.089|19.662|0|1|0|10,001.165|3.397|0.085|1.301|
|BOMP|Numerical optimization|1,014.99|12,263.245|1/1|100.0%|9.907|21.876|2,187.604|18.475|0|1|0|10,001.826|1.600|0.073|53.666|
|RTR_TTS|Geometric|1,071.62|12,886.065|26/30|86.7%|2.697|127.034|12,703.394|147.614|0|0|0|0|1.587|0.451|33.019|
|HJBA|Sampling and search|2,750.28|31,348.824|30/30|100.0%|51.454|18.062|1,806.178|29.626|0|9|0|3,048.556|1,904.199|1,320.838|23,239.427|
|BIAGT|Sampling and search|3,100.26|35,198.079|1/1|100.0%|2.305|20.100|2,010.000|31.389|0|0|0|0|3,681.555|4,578.831|24,896.304|
|RRTStarConnect|Sampling and search|3,631.92|41,045.582|30/30|100.0%|0.048|21.689|2,168.946|34.963|0|19|0|6,475.325|3,382.829|2,063.641|26,919.878|
|LaumondRS|Geometric|6,398.06|71,468.887|30/30|100.0%|1.165|17.400|1,740.000|25.197|0|0|0|0|817.243|3,320.879|65,565.568|
|SmoothBiRRT|Sampling and search|7,382.51|82,296.387|29/30|96.7%|14.262|31.129|3,112.865|51.294|0|15|0|5,248.707|4,428.113|1,641.708|67,813.700|
|WGRRT|Sampling and search|16,311.14|180,497.997|30/30|100.0%|0.247|37.502|3,750.233|60.874|0|19|0|6,406.174|3,408.736|3,665.711|163,206.269|
|BL_Dijkstra|Sampling and search|17,509.50|193,678.083|1/1|100.0%|33.136|29.479|2,947.897|38.564|0|1|0|10,022.576|499.490|65.237|180,104.320|
|NeuralFieldParking|Simulation-based|43,194.15|476,170.799|1/1|100.0%|7.840|17.200|1,720.000|24.705|0|0|0|0|4,601.478|4,873.525|464,951.091|
|OSEHS|Sampling and search|54,997.00|605,984.500|1/1|100.0%|17.521|17.298|1,729.812|24.249|0|1|0|10,185.712|5,516.744|5,159.919|583,368.064|
|BicchiTangents|Sampling and search|—|—|0/1|0.0%|0.193|—|—|—|0|—|—|—|—|—|—|
|GuidanceRules|Knowledge-based|—|—|0/1|0.0%|0.221|—|—|—|1|—|—|—|—|—|—|
|DFTPAV_Path|Numerical optimization|—|—|0/1|0.0%|3.997|—|—|—|0|—|—|—|—|—|—|
|GraphBellman|Sampling and search|—|—|0/1|0.0%|23.522|—|—|—|0|—|—|—|—|—|—|
|PointPotentialOCP|Numerical optimization|—|—|0/1|0.0%|97.882|—|—|—|0|—|—|—|—|—|—|

[Case data](cases/Case01.mat) · [Plot data](figures/data/HA_CG_01_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-02)

### Case 02

**Parallel · compact slot.** The start and goal match the first task. Shortening the nominal slot to 5.9 m reduces the space available for swinging the front end.

![Case 02. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-02.png)

**Case reference cost 1,324.214** · HyperplaneOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Stalled|Contact cost|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|HyperplaneOCP|Numerical optimization|**0**|1,324.214|1/1|100.0%|22.042|12.774|1,277.362|31.853|0|0|0|0|0.836|5.874|8.289|
|SE2_NMPC|Numerical optimization|5.40|1,395.722|1/1|100.0%|39.240|12.673|1,267.279|33.717|0|0|0|0|14.516|17.997|62.213|
|TriangleArea|Numerical optimization|27.01|1,681.904|1/1|100.0%|16.622|14.815|1,481.502|29.274|0|0|0|0|35.710|17.721|117.695|
|AnytimePSRO|Numerical optimization|30.95|1,734.070|1/1|100.0%|20.003|14.784|1,478.380|26.721|0|0|0|0|43.259|25.608|160.102|
|VPF|Numerical optimization|34.65|1,783.027|1/1|100.0%|73.764|17.362|1,736.236|26.659|0|0|0|0|1.054|4.860|14.218|
|STC|Numerical optimization|47.21|1,949.311|1/1|100.0%|21.900|17.302|1,730.153|56.933|0|0|0|0|30.811|19.161|112.253|
|Eta3|Numerical optimization|60.32|2,122.983|1/1|100.0%|84.560|20.882|2,088.155|30.871|0|0|0|0|1.795|0.454|1.709|
|DFTPAV_Path|Numerical optimization|66.80|2,208.748|1/1|100.0%|19.929|21.660|2,165.959|31.122|0|0|0|0|0.104|0.135|11.427|
|TEB|Sampling and search|98.12|2,623.471|30/30|100.0%|33.587|25.801|2,580.085|33.922|0|0|0|0|3.017|0.247|6.199|
|HA&#42;+CG|Sampling and search|101.53|2,668.739|1/1|100.0%|15.257|26.235|2,623.457|34.901|0|0|0|0|1.651|0.261|8.470|
|LIOM|Numerical optimization|103.89|2,699.960|1/1|100.0%|30.823|25.221|2,522.051|52.839|0|0|0|0|37.798|9.542|77.729|
|SLiFS|Numerical optimization|110.76|2,790.964|1/1|100.0%|23.065|26.446|2,644.605|21.395|0|0|0|0|21.872|3.472|99.619|
|KinoDeform|Numerical optimization|194.60|3,901.076|15/30|50.0%|34.387|38.208|3,820.810|78.775|0|0|0|0|0.866|0.090|0.534|
|RITP|Numerical optimization|236.05|4,450.070|1/1|100.0%|14.900|44.193|4,419.258|27.986|0|0|0|0|0.835|1.716|0.277|
|FeedbackParking|Simulation-based|236.19|4,451.829|1/1|100.0%|3.774|43.207|4,320.709|52.245|0|0|0|0|10.911|47.682|20.282|
|DL_IAPS_PJSO|Numerical optimization|269.24|4,889.586|1/1|100.0%|18.492|48.538|4,853.816|27.699|0|0|0|0|2.780|2.971|2.320|
|BiRRT_HC|Geometric|292.36|5,195.735|30/30|100.0%|5.632|47.560|4,755.995|85.686|0|1|0|333.335|3.109|1.460|16.152|
|CPRM|Sampling and search|344.88|5,891.142|22/30|73.3%|17.321|55.543|5,554.316|59.136|0|0|0|0|33.542|79.519|164.630|
|BiRRT_HCR|Geometric|388.48|6,468.545|10/30|33.3%|81.756|63.530|6,353.027|97.326|0|0|0|0|2.699|0.357|15.136|
|CC_PRM|Geometric|603.53|9,316.188|30/30|100.0%|15.257|91.359|9,135.850|172.258|0|0|0|0|2.924|0.396|4.759|
|PointPotentialOCP|Numerical optimization|755.19|11,253.619|1/1|100.0%|31.670|11.973|1,197.299|26.679|0|1|0|10,000.322|3.688|8.831|16.801|
|H_OBCA|Numerical optimization|777.56|11,620.819|1/1|100.0%|20.479|15.858|1,585.764|24.399|0|1|0|10,001.448|0.207|6.320|2.681|
|BOMP|Numerical optimization|799.76|11,914.800|1/1|100.0%|30.518|17.648|1,764.779|23.737|0|1|0|10,001.471|1.427|0.149|123.238|
|TDR_OBCA|Numerical optimization|861.66|12,734.427|1/1|100.0%|33.021|21.993|2,199.256|32.940|0|1|0|10,052.448|12.922|27.031|409.831|
|HJBA|Sampling and search|1,179.97|16,949.500|30/30|100.0%|51.854|23.222|2,322.238|36.777|0|13|0|4,368.617|386.695|290.920|9,544.252|
|Sinusoid_RTR|Geometric|1,211.14|17,362.287|13/30|43.3%|4.442|166.312|16,631.224|508.896|0|0|0|0|12.938|0.921|208.308|
|HOPE|Learning-based|1,275.29|18,211.779|30/30|100.0%|1.856|57.837|5,783.745|139.939|0|13|0|4,376.511|883.250|323.907|6,704.427|
|NeuralFieldParking|Simulation-based|1,407.10|19,957.189|1/1|100.0%|12.774|47.717|4,771.748|87.439|0|1|0|10,103.303|565.659|171.591|4,257.450|
|LamirauxSmooth|Geometric|1,697.15|23,798.086|30/30|100.0%|20.548|232.439|23,243.851|496.410|0|0|0|0|2.602|3.209|52.014|
|RTR_TTS|Geometric|2,097.51|29,099.750|24/30|80.0%|2.918|288.038|28,803.759|253.976|0|0|0|0|2.326|1.015|38.674|
|LaumondRS|Geometric|3,147.92|43,009.349|30/30|100.0%|14.982|21.676|2,167.642|32.462|0|30|0|10,209.253|4,637.098|1,303.864|24,659.030|
|BIAGT|Sampling and search|3,532.22|48,098.403|1/1|100.0%|1.487|38.000|3,800.000|64.405|0|1|0|10,143.865|608.022|2,723.954|30,758.157|
|RRTStarConnect|Sampling and search|3,622.37|49,292.182|30/30|100.0%|3.547|25.338|2,533.845|41.007|0|23|0|7,796.316|3,779.293|2,288.117|32,853.604|
|OSEHS|Sampling and search|3,795.76|51,588.262|1/1|100.0%|18.644|17.216|1,721.605|25.043|0|1|0|10,181.174|1,347.051|2,925.640|35,387.750|
|WGRRT|Sampling and search|10,757.01|143,770.011|27/30|90.0%|1.906|36.465|3,646.526|59.345|0|26|0|9,857.647|1,657.133|3,336.254|125,213.105|
|GuidanceRules|Knowledge-based|—|—|0/1|0.0%|0.023|—|—|—|1|—|—|—|—|—|—|
|BicchiTangents|Sampling and search|—|—|0/1|0.0%|0.159|—|—|—|0|—|—|—|—|—|—|
|DPGrid|Sampling and search|—|—|0/1|0.0%|1.066|—|—|—|0|—|—|—|—|—|—|
|GraphBellman|Sampling and search|—|—|0/1|0.0%|23.111|—|—|—|0|—|—|—|—|—|—|
|BL_Dijkstra|Sampling and search|—|—|0/1|0.0%|33.815|—|—|—|0|—|—|—|—|—|—|
|IndirectOCP|Numerical optimization|—|—|0/1|0.0%|45.207|—|—|—|0|—|—|—|—|—|—|
|SmoothBiRRT|Sampling and search|—|—|0/30|0.0%|97.038|—|—|—|0|—|—|—|—|—|—|
|TPCKC|Numerical optimization|—|—|0/1|0.0%|114.234|—|—|—|0|—|—|—|—|—|—|

[Case data](cases/Case02.mat) · [Plot data](figures/data/HA_CG_02_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-03)

### Case 03

**Perpendicular · skewed neighbors.** The two neighboring vehicles are skewed relative to the bay. The rear wall limits how far the vehicle can back in while straightening.

![Case 03. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-03.png)

**Case reference cost 989.917** · IndirectOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Stalled|Contact cost|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|IndirectOCP|Numerical optimization|**0**|989.917|1/1|100.0%|7.761|9.695|969.523|18.296|0|0|0|0|0.514|0.045|1.540|
|HyperplaneOCP|Numerical optimization|0.55|995.341|1/1|100.0%|4.315|9.481|948.066|18.713|0|0|0|0|2.806|0.769|24.987|
|PointPotentialOCP|Numerical optimization|6.21|1,051.355|1/1|100.0%|2.658|9.433|943.292|19.565|0|0|0|0|18.300|14.354|55.843|
|SE2_NMPC|Numerical optimization|7.50|1,064.125|1/1|100.0%|9.881|9.434|943.361|19.563|0|0|0|0|19.415|15.240|66.546|
|AnytimePSRO|Numerical optimization|9.12|1,080.208|1/1|100.0%|3.570|9.622|962.218|18.680|0|0|0|0|5.134|24.300|69.876|
|TriangleArea|Numerical optimization|10.10|1,089.931|1/1|100.0%|4.343|9.482|948.160|19.453|0|0|0|0|8.926|28.682|84.708|
|H_OBCA|Numerical optimization|16.72|1,155.405|1/1|100.0%|2.424|11.394|1,139.382|14.186|0|0|0|0|0.633|0.067|1.137|
|Eta3|Numerical optimization|23.33|1,220.863|1/1|100.0%|22.653|11.952|1,195.168|17.710|0|0|0|0|0.224|0.017|7.744|
|BOMP|Numerical optimization|47.43|1,459.417|1/1|100.0%|4.796|14.284|1,428.441|12.244|0|0|0|0|0.230|0.018|18.483|
|BicchiTangents|Sampling and search|54.71|1,531.485|1/1|100.0%|0.172|13.403|1,340.250|17.644|0|0|0|0|26.076|101.473|46.042|
|TDR_OBCA|Numerical optimization|55.72|1,541.462|1/1|100.0%|1.938|14.331|1,433.082|18.297|0|0|0|0|10.817|0.842|78.423|
|RTR_TTS|Geometric|62.95|1,613.037|30/30|100.0%|0.016|15.701|1,570.105|23.083|0|0|0|0|7.517|0.020|12.313|
|TPCKC|Numerical optimization|72.50|1,707.633|1/1|100.0%|4.083|9.485|948.534|19.163|0|0|0|0|66.299|25.845|647.792|
|DPGrid|Sampling and search|78.65|1,768.527|1/1|100.0%|2.678|16.839|1,683.932|19.072|0|0|0|0|0.476|0.089|64.959|
|LIOM|Numerical optimization|92.47|1,905.279|1/1|100.0%|18.178|17.135|1,713.523|18.519|0|0|0|0|83.241|13.383|76.612|
|SLiFS|Numerical optimization|96.59|1,946.043|1/1|100.0%|7.289|18.604|1,860.352|14.459|0|0|0|0|12.016|1.928|57.288|
|TEB|Sampling and search|98.04|1,960.406|30/30|100.0%|23.047|19.300|1,930.034|20.221|0|0|0|0|0.563|0.148|9.439|
|HA&#42;+CG|Sampling and search|100.97|1,989.426|1/1|100.0%|0.397|19.414|1,941.404|20.376|0|0|0|0|4.424|0.335|22.887|
|VPF|Numerical optimization|133.40|2,310.496|1/1|100.0%|16.537|22.756|2,275.599|14.365|0|0|0|0|2.867|4.075|13.591|
|KinoDeform|Numerical optimization|154.38|2,518.154|30/30|100.0%|1.376|24.834|2,483.384|33.806|0|0|0|0|0.516|0.069|0.380|
|CC_PRM|Geometric|185.38|2,825.021|30/30|100.0%|0.068|27.849|2,784.859|32.932|0|0|0|0|1.881|0.257|5.092|
|BiRRT_HC|Geometric|189.53|2,866.111|30/30|100.0%|0.015|28.061|2,806.060|47.901|0|0|0|0|1.095|0.307|10.748|
|BIAGT|Sampling and search|210.62|3,074.846|1/1|100.0%|0.033|21.936|2,193.551|35.242|0|0|0|0|37.158|182.613|626.282|
|DL_IAPS_PJSO|Numerical optimization|225.40|3,221.153|1/1|100.0%|3.390|32.068|3,206.785|12.037|0|0|0|0|0.089|0.513|1.728|
|BiRRT_HCR|Geometric|248.09|3,445.847|30/30|100.0%|0.051|33.901|3,390.098|44.777|0|0|0|0|2.516|0.126|8.330|
|RITP|Numerical optimization|255.40|3,518.123|1/1|100.0%|0.219|35.008|3,500.759|15.534|0|0|0|0|1.293|0.352|0.184|
|HOPE|Learning-based|282.41|3,785.520|30/30|100.0%|0.951|15.604|1,560.403|25.677|0|0|0|0|51.451|73.080|2,074.909|
|LaumondRS|Geometric|308.27|4,041.496|30/30|100.0%|0.283|13.615|1,361.467|20.353|0|0|0|0|228.876|534.255|1,896.544|
|FeedbackParking|Simulation-based|374.16|4,693.837|1/1|100.0%|4.359|46.095|4,609.518|60.707|0|0|0|0|1.563|0.279|21.771|
|CPRM|Sampling and search|376.10|4,713.031|30/30|100.0%|10.231|45.271|4,527.091|47.950|0|0|0|0|11.866|10.895|115.228|
|NeuralFieldParking|Simulation-based|388.41|4,834.857|1/1|100.0%|3.832|22.349|2,234.898|35.254|0|0|0|0|391.923|53.133|2,119.649|
|Sinusoid_RTR|Geometric|411.35|5,061.977|30/30|100.0%|0.596|49.724|4,972.374|69.651|0|0|0|0|2.652|0.004|17.296|
|LamirauxSmooth|Geometric|583.18|6,762.875|30/30|100.0%|0.882|66.291|6,629.058|127.141|0|0|0|0|0.208|0.053|6.415|
|RRTStarConnect|Sampling and search|1,175.12|12,622.603|30/30|100.0%|0.017|15.182|1,518.238|23.245|0|1|0|337.372|196.599|384.924|10,162.224|
|HJBA|Sampling and search|1,412.43|14,971.753|30/30|100.0%|53.889|17.432|1,743.215|27.643|0|5|0|1,676.457|269.452|497.280|10,757.707|
|BL_Dijkstra|Sampling and search|2,920.16|29,897.114|1/1|100.0%|10.423|21.700|2,170.000|28.992|0|1|0|10,005.345|1,008.144|1,479.222|15,205.411|
|SmoothBiRRT|Sampling and search|3,236.63|33,029.909|29/30|96.7%|9.732|25.952|2,595.192|42.459|0|2|0|693.452|494.839|348.114|28,855.853|
|WGRRT|Sampling and search|7,012.52|70,407.983|30/30|100.0%|2.207|25.429|2,542.862|41.173|0|24|0|8,063.576|656.457|1,443.875|57,660.040|
|GuidanceRules|Knowledge-based|—|—|0/1|0.0%|0.004|—|—|—|0|—|—|—|—|—|—|
|DFTPAV_Path|Numerical optimization|—|—|0/1|0.0%|9.893|—|—|—|0|—|—|—|—|—|—|
|GraphBellman|Sampling and search|—|—|0/1|0.0%|18.277|—|—|—|0|—|—|—|—|—|—|
|STC|Numerical optimization|—|—|0/1|0.0%|45.775|—|—|—|0|—|—|—|—|—|—|
|OSEHS|Sampling and search|—|—|0/1|0.0%|97.031|—|—|—|0|—|—|—|—|—|—|

[Case data](cases/Case03.mat) · [Plot data](figures/data/HA_CG_03_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-04)

### Case 04

**Angled · asymmetric mouth.** Two curbs bound an angled approach. The neighboring cars leave unequal clearance on the two sides of the entrance.

![Case 04. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-04.png)

**Case reference cost 1,042.326** · IndirectOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Stalled|Contact cost|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|IndirectOCP|Numerical optimization|**0**|1,042.326|1/1|100.0%|11.054|10.201|1,020.072|20.239|0|0|0|0|0.348|0.045|1.621|
|SE2_NMPC|Numerical optimization|1.57|1,058.694|1/1|100.0%|50.039|10.004|1,000.393|21.223|0|0|0|0|7.939|3.864|25.276|
|HyperplaneOCP|Numerical optimization|2.03|1,063.460|1/1|100.0%|5.931|10.068|1,006.847|19.914|0|0|0|0|4.160|4.365|28.173|
|VPF|Numerical optimization|7.40|1,119.491|1/1|100.0%|2.445|10.619|1,061.926|17.017|0|0|0|0|4.418|4.763|31.367|
|STC|Numerical optimization|14.23|1,190.680|1/1|100.0%|2.569|10.226|1,022.602|21.230|0|0|0|0|17.110|22.239|107.500|
|AnytimePSRO|Numerical optimization|14.86|1,197.166|1/1|100.0%|2.859|10.195|1,019.492|19.844|0|0|0|0|5.918|28.905|123.006|
|H_OBCA|Numerical optimization|15.93|1,208.417|1/1|100.0%|2.699|11.919|1,191.873|14.556|0|0|0|0|0.643|0.047|1.299|
|TriangleArea|Numerical optimization|23.76|1,290.013|1/1|100.0%|5.469|10.022|1,002.162|21.205|0|0|0|0|3.879|36.452|226.315|
|TPCKC|Numerical optimization|23.87|1,291.153|1/1|100.0%|64.174|10.060|1,006.017|20.539|0|0|0|0|35.401|0.602|228.592|
|RTR_TTS|Geometric|39.43|1,453.334|30/30|100.0%|0.034|14.215|1,421.498|17.330|0|0|0|0|3.566|0.044|10.896|
|DFTPAV_Path|Numerical optimization|43.77|1,498.501|1/1|100.0%|2.466|14.750|1,474.970|18.259|0|0|0|0|0.157|0.074|5.042|
|Eta3|Numerical optimization|46.97|1,531.889|1/1|100.0%|33.899|15.092|1,509.163|18.710|0|0|0|0|1.099|0.194|2.722|
|BOMP|Numerical optimization|47.69|1,539.427|1/1|100.0%|11.041|15.105|1,510.465|12.280|0|0|0|0|0.245|0.021|16.416|
|TEB|Sampling and search|91.19|1,992.798|30/30|100.0%|24.146|19.639|1,963.917|21.410|0|0|0|0|0.593|0.210|6.667|
|HA&#42;+CG|Sampling and search|93.02|2,011.872|1/1|100.0%|0.278|19.753|1,975.256|21.412|0|0|0|0|0.141|0.026|15.038|
|DPGrid|Sampling and search|99.76|2,082.184|1/1|100.0%|4.696|19.329|1,932.875|19.473|0|0|0|0|4.105|2.940|122.791|
|LIOM|Numerical optimization|104.25|2,128.915|1/1|100.0%|5.544|19.884|1,988.381|20.532|0|0|0|0|39.864|15.030|65.108|
|SLiFS|Numerical optimization|163.74|2,748.986|1/1|100.0%|9.982|26.640|2,663.955|8.684|0|0|0|0|14.598|5.487|56.262|
|KinoDeform|Numerical optimization|165.64|2,768.835|30/30|100.0%|2.199|27.350|2,735.045|32.815|0|0|0|0|0.540|0.112|0.323|
|BiRRT_HC|Geometric|206.38|3,193.523|30/30|100.0%|0.021|31.286|3,128.615|53.283|0|0|0|0|1.063|0.325|10.237|
|DL_IAPS_PJSO|Numerical optimization|218.42|3,318.981|1/1|100.0%|6.241|33.034|3,303.426|13.598|0|0|0|0|0.205|0.946|0.807|
|CC_PRM|Geometric|257.67|3,728.108|30/30|100.0%|0.143|36.790|3,678.970|42.002|0|0|0|0|1.723|0.334|5.079|
|RITP|Numerical optimization|297.95|4,147.946|1/1|100.0%|0.180|41.278|4,127.830|18.098|0|0|0|0|1.625|0.148|0.245|
|BiRRT_HCR|Geometric|313.84|4,313.597|30/30|100.0%|0.098|42.503|4,250.320|51.198|0|0|0|0|2.775|0.216|9.089|
|Sinusoid_RTR|Geometric|372.00|4,919.783|30/30|100.0%|0.861|48.328|4,832.810|67.544|0|0|0|0|2.008|0.014|17.406|
|GuidanceRules|Knowledge-based|442.83|5,658.104|1/1|100.0%|0.011|12.415|1,241.496|18.668|0|0|0|0|562.283|1,691.380|2,144.278|
|CPRM|Sampling and search|444.14|5,671.763|30/30|100.0%|9.909|44.237|4,423.670|48.791|0|2|0|670.663|51.453|73.709|403.477|
|FeedbackParking|Simulation-based|725.62|8,605.601|1/1|100.0%|6.000|84.686|8,468.596|123.136|0|0|0|0|0.543|0.093|13.233|
|PointPotentialOCP|Numerical optimization|963.69|11,087.106|1/1|100.0%|21.817|10.004|1,000.428|21.215|0|1|0|10,009.081|13.174|7.472|35.736|
|TDR_OBCA|Numerical optimization|1,018.11|11,654.361|1/1|100.0%|3.364|14.556|1,455.633|21.437|0|1|0|10,000.960|10.561|2.413|163.358|
|LamirauxSmooth|Geometric|1,069.20|12,186.887|30/30|100.0%|1.843|119.299|11,929.931|240.299|0|0|0|0|2.949|2.431|11.277|
|BL_Dijkstra|Sampling and search|1,447.71|16,132.146|1/1|100.0%|8.753|20.820|2,082.035|28.547|0|0|0|0|159.628|28.813|13,833.123|
|BicchiTangents|Sampling and search|1,485.32|16,524.248|1/1|100.0%|0.167|13.549|1,354.944|19.258|0|0|0|0|844.245|2,980.373|11,325.429|
|RRTStarConnect|Sampling and search|3,825.12|40,912.551|30/30|100.0%|0.029|21.735|2,173.469|35.271|0|3|0|1,004.858|588.360|921.538|36,189.055|
|HJBA|Sampling and search|5,546.45|58,854.412|30/30|100.0%|49.770|15.795|1,579.487|23.060|0|10|0|3,376.676|651.991|2,121.668|51,101.531|
|SmoothBiRRT|Sampling and search|6,453.32|68,306.967|29/30|96.7%|21.305|31.336|3,133.565|51.196|0|9|0|3,120.425|1,707.598|1,704.175|58,590.008|
|HOPE|Learning-based|7,758.58|81,912.041|29/30|96.7%|4.390|27.154|2,715.420|49.981|0|13|0|4,538.182|1,194.568|3,150.646|70,263.244|
|LaumondRS|Geometric|8,156.60|86,060.715|30/30|100.0%|0.168|14.300|1,430.000|19.755|0|0|0|0|961.933|2,944.091|80,704.936|
|NeuralFieldParking|Simulation-based|9,141.39|96,325.363|1/1|100.0%|6.170|22.630|2,263.026|34.149|0|0|0|0|890.677|3,200.624|89,936.888|
|BIAGT|Sampling and search|16,480.05|172,818.154|1/1|100.0%|0.083|30.161|3,016.096|48.139|0|1|0|10,065.339|2,009.067|3,639.451|154,040.062|
|WGRRT|Sampling and search|26,957.39|282,026.174|30/30|100.0%|2.085|37.489|3,748.896|61.636|0|24|0|8,149.512|1,913.839|4,639.618|263,512.672|
|OSEHS|Sampling and search|37,096.45|387,708.265|1/1|100.0%|5.110|14.040|1,404.005|19.072|0|1|0|10,196.999|187.655|5,737.215|370,163.319|
|GraphBellman|Sampling and search|—|—|0/1|0.0%|40.567|—|—|—|0|—|—|—|—|—|—|

[Case data](cases/Case04.mat) · [Plot data](figures/data/HA_CG_04_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-05)

### Case 05

**Irregular · four-car pocket.** Four parked vehicles form an irregular pocket. The planner must find a way into the opening while reserving room to align the body.

![Case 05. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-05.png)

**Case reference cost 952.759** · HyperplaneOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Stalled|Contact cost|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|HyperplaneOCP|Numerical optimization|**0**|952.759|1/1|100.0%|4.037|9.116|911.631|18.194|0|0|0|0|0.074|0.053|22.806|
|IndirectOCP|Numerical optimization|1.18|964.008|1/1|100.0%|10.607|9.442|944.182|18.033|0|0|0|0|0.449|0.075|1.270|
|SE2_NMPC|Numerical optimization|5.61|1,006.208|1/1|100.0%|25.027|9.090|909.033|18.793|0|0|0|0|7.839|2.241|68.302|
|PointPotentialOCP|Numerical optimization|5.93|1,009.272|1/1|100.0%|5.088|9.090|908.959|18.790|0|0|0|0|9.316|0.342|71.865|
|VPF|Numerical optimization|10.60|1,053.772|1/1|100.0%|5.322|10.160|1,015.979|17.199|0|0|0|0|0.518|0.202|19.874|
|AnytimePSRO|Numerical optimization|16.03|1,105.451|1/1|100.0%|8.958|10.107|1,010.686|15.760|0|0|0|0|9.636|8.300|61.070|
|H_OBCA|Numerical optimization|16.22|1,107.267|1/1|100.0%|4.242|10.907|1,090.720|13.748|0|0|0|0|0.874|0.128|1.798|
|TriangleArea|Numerical optimization|19.22|1,135.874|1/1|100.0%|3.798|9.894|989.362|19.955|0|0|0|0|3.982|22.967|99.608|
|Eta3|Numerical optimization|19.59|1,139.430|1/1|100.0%|12.545|11.157|1,115.748|17.231|0|0|0|0|0.856|0.007|5.588|
|STC|Numerical optimization|48.48|1,414.610|1/1|100.0%|2.989|12.524|1,252.429|23.710|0|0|0|0|23.505|28.612|86.354|
|BOMP|Numerical optimization|53.53|1,462.797|1/1|100.0%|8.398|14.284|1,428.395|11.621|0|0|0|0|0.303|0.028|22.450|
|TDR_OBCA|Numerical optimization|80.63|1,720.950|1/1|100.0%|4.047|15.635|1,563.476|19.393|0|0|0|0|11.700|9.084|117.299|
|BicchiTangents|Sampling and search|128.55|2,177.554|1/1|100.0%|0.171|12.939|1,293.949|18.878|0|0|0|0|27.534|163.553|673.641|
|TEB|Sampling and search|139.38|2,280.708|30/30|100.0%|26.360|22.534|2,253.396|21.002|0|0|0|0|0.811|0.316|5.183|
|HA&#42;+CG|Sampling and search|146.07|2,344.406|1/1|100.0%|0.820|23.056|2,305.598|22.288|0|0|0|0|0.346|0.178|15.995|
|RITP|Numerical optimization|151.43|2,395.485|1/1|100.0%|0.572|23.832|2,383.175|11.689|0|0|0|0|0.229|2.65e-04|0.392|
|DPGrid|Sampling and search|185.64|2,721.484|1/1|100.0%|86.435|26.243|2,624.286|24.314|0|0|0|0|2.788|1.162|68.934|
|BiRRT_HC|Geometric|190.41|2,766.887|30/30|100.0%|0.020|27.130|2,712.992|42.889|0|0|0|0|0.395|0.061|10.551|
|KinoDeform|Numerical optimization|192.07|2,782.710|29/30|96.7%|4.049|27.387|2,738.679|42.692|0|0|0|0|0.827|0.113|0.399|
|SLiFS|Numerical optimization|196.83|2,828.042|1/1|100.0%|5.419|26.605|2,660.470|15.704|0|0|0|0|19.531|10.306|122.033|
|DL_IAPS_PJSO|Numerical optimization|198.51|2,844.099|1/1|100.0%|3.485|28.286|2,828.574|12.602|0|0|0|0|0.515|1.170|1.239|
|LIOM|Numerical optimization|230.52|3,149.059|1/1|100.0%|16.661|29.432|2,943.158|28.972|0|0|0|0|23.518|14.432|138.980|
|BIAGT|Sampling and search|253.61|3,369.068|1/1|100.0%|0.026|20.935|2,093.520|33.780|0|0|0|0|69.877|179.334|992.557|
|OSEHS|Sampling and search|283.92|3,657.819|1/1|100.0%|0.099|12.767|1,276.689|19.698|0|0|0|0|59.960|166.119|2,135.354|
|BiRRT_HCR|Geometric|304.32|3,852.216|30/30|100.0%|0.076|37.915|3,791.524|48.344|0|0|0|0|3.002|0.068|9.278|
|LaumondRS|Geometric|305.08|3,859.402|30/30|100.0%|0.620|13.535|1,353.496|19.993|0|0|0|0|56.289|190.579|2,239.045|
|CC_PRM|Geometric|317.37|3,976.526|30/30|100.0%|0.326|39.189|3,918.938|50.041|0|0|0|0|1.554|0.220|5.773|
|CPRM|Sampling and search|341.45|4,205.945|27/30|90.0%|16.392|39.619|3,961.910|37.307|0|0|0|0|11.972|9.085|185.672|
|NeuralFieldParking|Simulation-based|529.44|5,997.026|1/1|100.0%|6.480|12.987|1,298.690|19.898|0|0|0|0|229.973|160.768|4,287.697|
|HOPE|Learning-based|542.18|6,118.392|30/30|100.0%|0.784|16.173|1,617.324|27.585|0|2|0|670.082|82.508|211.713|3,509.180|
|HJBA|Sampling and search|739.35|7,996.976|30/30|100.0%|49.114|17.987|1,798.652|29.557|0|4|0|1,339.796|94.426|338.905|4,395.639|
|BL_Dijkstra|Sampling and search|878.27|9,320.535|1/1|100.0%|17.717|13.074|1,307.370|19.681|0|0|0|0|708.088|189.521|7,095.875|
|LamirauxSmooth|Geometric|961.13|10,109.965|30/30|100.0%|1.665|98.998|9,899.828|194.205|0|0|0|0|0.661|0.054|15.216|
|TPCKC|Numerical optimization|1,075.60|11,200.596|1/1|100.0%|8.002|9.117|911.732|18.458|0|1|0|10,008.752|14.917|6.106|240.631|
|Sinusoid_RTR|Geometric|1,257.06|12,929.469|8/30|26.7%|5.120|123.897|12,389.716|337.267|0|0|0|0|1.747|2.209|198.530|
|RRTStarConnect|Sampling and search|1,361.70|13,926.467|30/30|100.0%|0.035|17.685|1,768.538|28.824|0|4|0|1,339.356|108.839|243.471|10,437.439|
|WGRRT|Sampling and search|2,020.56|20,203.854|30/30|100.0%|2.660|30.500|3,049.966|53.294|0|18|0|6,047.142|322.221|502.915|10,228.316|
|RTR_TTS|Geometric|2,284.30|22,716.588|27/30|90.0%|2.102|224.674|22,467.384|211.149|0|0|0|0|1.240|0.062|36.752|
|SmoothBiRRT|Sampling and search|2,526.88|25,027.845|17/30|56.7%|56.871|22.131|2,213.078|35.586|0|2|0|1,181.249|103.506|268.842|21,225.583|
|GuidanceRules|Knowledge-based|—|—|0/1|0.0%|0.037|—|—|—|1|—|—|—|—|—|—|
|FeedbackParking|Simulation-based|—|—|0/1|0.0%|3.730|—|—|—|0|—|—|—|—|—|—|
|DFTPAV_Path|Numerical optimization|—|—|0/1|0.0%|4.658|—|—|—|0|—|—|—|—|—|—|
|GraphBellman|Sampling and search|—|—|0/1|0.0%|33.461|—|—|—|0|—|—|—|—|—|—|

[Case data](cases/Case05.mat) · [Plot data](figures/data/HA_CG_05_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-06)

### Case 06

**Twin pillars · staggered bay entrance.** Two staggered pillars constrain the entrance between parked cars. The vehicle must clear both pillars before it settles against the back wall.

![Case 06. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-06.png)

**Case reference cost 1,063.711** · SE2_NMPC, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Stalled|Contact cost|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|SE2_NMPC|Numerical optimization|**0**|1,063.711|1/1|100.0%|20.825|10.293|1,029.280|20.550|0|0|0|0|2.557|3.449|7.876|
|HyperplaneOCP|Numerical optimization|0.86|1,072.901|1/1|100.0%|46.110|10.333|1,033.333|18.656|0|0|0|0|0.575|0.021|20.315|
|TPCKC|Numerical optimization|10.94|1,180.064|1/1|100.0%|57.284|10.352|1,035.225|18.742|0|0|0|0|15.598|3.572|106.927|
|H_OBCA|Numerical optimization|15.42|1,227.758|1/1|100.0%|19.157|12.109|1,210.876|14.039|0|0|0|0|1.215|0.059|1.569|
|AnytimePSRO|Numerical optimization|20.40|1,280.705|1/1|100.0%|20.844|11.924|1,192.387|16.266|0|0|0|0|8.517|1.061|62.474|
|TriangleArea|Numerical optimization|23.56|1,314.307|1/1|100.0%|25.914|11.860|1,186.012|32.047|0|0|0|0|4.177|0.904|91.166|
|Eta3|Numerical optimization|29.52|1,377.727|1/1|100.0%|25.328|13.363|1,336.267|24.016|0|0|0|0|11.079|0.272|6.093|
|RTR_TTS|Geometric|66.29|1,768.820|30/30|100.0%|0.026|17.250|1,724.979|23.955|0|0|0|0|6.720|2.67e-08|13.167|
|BicchiTangents|Sampling and search|88.54|2,005.567|1/1|100.0%|0.194|13.902|1,390.171|21.155|0|0|0|0|32.189|79.889|482.163|
|TDR_OBCA|Numerical optimization|114.68|2,283.557|1/1|100.0%|28.397|20.830|2,083.034|19.259|0|0|0|0|15.438|3.692|162.133|
|DFTPAV_Path|Numerical optimization|133.21|2,480.667|1/1|100.0%|20.871|24.380|2,438.040|26.304|0|0|0|0|0.854|1.522|13.947|
|DPGrid|Sampling and search|137.02|2,521.175|1/1|100.0%|10.812|22.579|2,257.930|25.436|0|0|0|0|0.256|0.035|237.518|
|VPF|Numerical optimization|146.40|2,620.995|1/1|100.0%|27.063|25.359|2,535.853|33.019|0|0|0|0|0.956|1.216|49.951|
|SLiFS|Numerical optimization|169.29|2,864.428|1/1|100.0%|17.843|26.620|2,661.983|17.030|0|0|0|0|14.150|3.774|167.492|
|TEB|Sampling and search|176.39|2,940.019|30/30|100.0%|35.668|29.001|2,900.106|28.777|0|0|0|0|3.398|0.497|7.241|
|HA&#42;+CG|Sampling and search|183.19|3,012.325|1/1|100.0%|6.796|29.726|2,972.625|30.392|0|0|0|0|1.673|0.179|7.457|
|LIOM|Numerical optimization|192.33|3,109.569|1/1|100.0%|16.733|29.335|2,933.459|29.027|0|0|0|0|40.959|6.143|99.982|
|RITP|Numerical optimization|196.99|3,159.160|1/1|100.0%|6.658|31.394|3,139.448|18.285|0|0|0|0|0.260|0.197|0.970|
|KinoDeform|Numerical optimization|238.93|3,605.233|30/30|100.0%|3.854|35.557|3,555.739|48.281|0|0|0|0|0.688|0.096|0.430|
|BiRRT_HC|Geometric|242.92|3,647.627|29/30|96.7%|0.028|35.670|3,566.970|61.359|1|0|0|0|1.834|0.463|17.000|
|CC_PRM|Geometric|246.97|3,690.784|30/30|100.0%|0.137|36.348|3,634.778|46.118|0|0|0|0|1.964|0.237|7.687|
|NeuralFieldParking|Simulation-based|254.41|3,769.869|1/1|100.0%|6.415|23.428|2,342.815|36.401|0|0|0|0|1.263|8.717|1,380.673|
|BiRRT_HCR|Geometric|301.42|4,269.942|30/30|100.0%|0.079|41.980|4,197.966|57.542|0|0|0|0|2.044|0.087|12.303|
|DL_IAPS_PJSO|Numerical optimization|302.84|4,285.070|1/1|100.0%|8.046|42.649|4,264.928|17.441|0|0|0|0|0.259|0.488|1.954|
|HOPE|Learning-based|344.73|4,730.653|30/30|100.0%|1.114|22.460|2,246.021|36.584|0|2|0|666.775|57.984|45.888|1,677.400|
|GraphBellman|Sampling and search|360.76|4,901.138|1/1|100.0%|22.179|15.014|1,501.446|22.463|0|0|0|0|577.590|77.834|2,721.805|
|CPRM|Sampling and search|398.06|5,297.881|30/30|100.0%|10.789|50.598|5,059.804|51.323|0|0|0|0|2.252|3.988|180.514|
|BL_Dijkstra|Sampling and search|583.15|7,266.751|1/1|100.0%|18.614|14.381|1,438.135|20.813|0|0|0|0|655.706|15.159|5,136.938|
|LaumondRS|Geometric|627.41|7,737.522|30/30|100.0%|6.727|18.606|1,860.552|29.569|0|0|0|0|16.880|31.868|5,798.651|
|Sinusoid_RTR|Geometric|762.28|9,172.119|13/30|43.3%|3.979|89.918|8,991.776|138.221|0|0|0|0|4.778|0.257|37.087|
|LamirauxSmooth|Geometric|921.96|10,870.731|30/30|100.0%|7.952|106.495|10,649.534|207.892|0|0|0|0|3.001|0.058|10.246|
|BOMP|Numerical optimization|995.87|11,656.903|1/1|100.0%|27.183|16.205|1,620.542|11.978|0|1|0|10,000.123|0.277|0.023|23.960|
|HJBA|Sampling and search|1,099.75|12,761.872|30/30|100.0%|51.687|20.302|2,030.166|33.425|0|6|0|2,008.070|231.328|463.414|7,995.469|
|BIAGT|Sampling and search|1,484.10|16,850.204|1/1|100.0%|0.447|22.412|2,241.164|34.960|0|1|0|10,055.078|32.509|75.930|4,410.564|
|RRTStarConnect|Sampling and search|1,620.73|18,303.599|30/30|100.0%|0.043|24.614|2,461.378|39.762|0|4|0|1,343.757|311.904|382.550|13,764.247|
|WGRRT|Sampling and search|3,127.99|34,336.474|30/30|100.0%|2.584|28.775|2,877.546|48.023|0|21|0|7,124.333|445.168|732.804|23,108.600|
|SmoothBiRRT|Sampling and search|3,716.17|40,593.042|24/30|80.0%|42.883|23.701|2,370.054|37.858|0|4|0|1,677.727|587.075|548.277|35,372.051|
|GuidanceRules|Knowledge-based|—|—|0/1|0.0%|0.002|—|—|—|0|—|—|—|—|—|—|
|FeedbackParking|Simulation-based|—|—|0/1|0.0%|7.971|—|—|—|0|—|—|—|—|—|—|
|STC|Numerical optimization|—|—|0/1|0.0%|8.536|—|—|—|0|—|—|—|—|—|—|
|PointPotentialOCP|Numerical optimization|—|—|0/1|0.0%|9.381|—|—|—|1|—|—|—|—|—|—|
|IndirectOCP|Numerical optimization|—|—|0/1|0.0%|36.187|—|—|—|0|—|—|—|—|—|—|
|OSEHS|Sampling and search|—|—|0/1|0.0%|97.021|—|—|—|0|—|—|—|—|—|—|

[Case data](cases/Case06.mat) · [Plot data](figures/data/HA_CG_06_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-07)

### Case 07

**End bay · wall and side row.** A wall and a row of vehicles border an end bay. This local layout retains five parked vehicles and one wall from TPCAP case 17.

![Case 07. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-07.png)

**Case reference cost 896.370** · IndirectOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Stalled|Contact cost|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|IndirectOCP|Numerical optimization|**0**|896.370|1/1|100.0%|8.018|8.779|877.879|16.593|0|0|0|0|0.356|0.011|1.531|
|PointPotentialOCP|Numerical optimization|5.06|941.734|1/1|100.0%|3.711|8.637|863.730|16.994|0|0|0|0|4.293|10.346|46.370|
|HyperplaneOCP|Numerical optimization|6.02|950.313|1/1|100.0%|12.717|8.665|866.490|16.448|0|0|0|0|2.911|1.497|62.966|
|SE2_NMPC|Numerical optimization|7.26|961.467|1/1|100.0%|20.917|8.637|863.714|16.994|0|0|0|0|5.228|11.739|63.793|
|TriangleArea|Numerical optimization|7.90|967.177|1/1|100.0%|28.626|8.677|867.725|16.890|0|0|0|0|12.550|16.916|53.096|
|AnytimePSRO|Numerical optimization|12.74|1,010.593|1/1|100.0%|6.323|8.813|881.291|16.349|0|0|0|0|25.306|1.820|85.827|
|VPF|Numerical optimization|16.05|1,040.279|1/1|100.0%|34.619|9.389|938.938|14.348|0|0|0|0|2.383|8.567|76.043|
|H_OBCA|Numerical optimization|19.31|1,069.467|1/1|100.0%|4.034|10.547|1,054.661|12.212|0|0|0|0|0.588|0.033|1.973|
|Eta3|Numerical optimization|35.15|1,211.456|1/1|100.0%|11.558|11.797|1,179.689|16.048|0|0|0|0|0.358|0.076|15.285|
|DFTPAV_Path|Numerical optimization|42.32|1,275.741|1/1|100.0%|12.112|12.384|1,238.362|15.728|0|0|0|0|0.833|0.034|20.784|
|TPCKC|Numerical optimization|45.48|1,304.062|1/1|100.0%|3.943|8.667|866.658|16.719|0|0|0|0|36.002|2.025|382.659|
|BOMP|Numerical optimization|50.19|1,346.296|1/1|100.0%|8.364|13.272|1,327.153|11.586|0|0|0|0|0.265|0.037|7.255|
|BiRRT_HC|Geometric|55.20|1,391.178|30/30|100.0%|0.009|13.649|1,364.876|22.696|0|0|0|0|1.120|0.285|2.201|
|TEB|Sampling and search|71.58|1,537.975|30/30|100.0%|33.792|15.070|1,507.003|17.414|0|0|0|0|3.175|0.505|9.878|
|TDR_OBCA|Numerical optimization|75.50|1,573.144|1/1|100.0%|36.406|13.688|1,368.751|24.075|0|0|0|0|12.189|0.703|167.425|
|HA&#42;+CG|Sampling and search|78.05|1,596.020|1/1|100.0%|0.246|15.282|1,528.216|17.981|0|0|0|0|3.130|0.429|46.264|
|RITP|Numerical optimization|121.56|1,986.040|1/1|100.0%|0.226|19.737|1,973.721|11.466|0|0|0|0|0.232|0.191|0.429|
|STC|Numerical optimization|154.93|2,285.117|1/1|100.0%|3.127|21.134|2,113.365|28.465|0|0|0|0|24.376|18.401|100.510|
|NeuralFieldParking|Simulation-based|168.03|2,402.577|1/1|100.0%|7.044|20.045|2,004.510|31.759|0|0|0|0|13.581|0.073|352.654|
|CPRM|Sampling and search|193.24|2,628.505|30/30|100.0%|12.394|18.151|1,815.119|20.416|0|0|0|0|4.319|11.920|776.731|
|CC_PRM|Geometric|194.65|2,641.133|30/30|100.0%|0.097|26.000|2,599.983|32.480|0|0|0|0|2.595|0.348|5.727|
|LaumondRS|Geometric|198.25|2,673.435|30/30|100.0%|0.127|12.221|1,222.131|17.755|0|0|0|0|54.845|0.807|1,377.897|
|RTR_TTS|Geometric|209.73|2,776.297|30/30|100.0%|0.018|27.306|2,730.640|26.476|0|0|0|0|6.084|3.23e-10|13.097|
|SLiFS|Numerical optimization|213.75|2,812.351|1/1|100.0%|37.630|26.837|2,683.683|17.610|0|0|0|0|15.307|1.093|94.657|
|DPGrid|Sampling and search|222.50|2,890.783|1/1|100.0%|5.887|26.204|2,620.355|31.403|0|0|0|0|2.929|2.208|233.888|
|DL_IAPS_PJSO|Numerical optimization|244.70|3,089.757|1/1|100.0%|24.181|30.766|3,076.553|12.363|0|0|0|0|0.006|0.226|0.609|
|BicchiTangents|Sampling and search|245.89|3,100.456|1/1|100.0%|0.179|14.977|1,497.689|25.086|0|0|0|0|82.462|69.247|1,425.971|
|KinoDeform|Numerical optimization|260.12|3,227.975|30/30|100.0%|2.886|31.796|3,179.554|47.074|0|0|0|0|0.667|0.126|0.554|
|BIAGT|Sampling and search|296.45|3,553.697|1/1|100.0%|0.017|19.312|1,931.220|31.675|0|0|0|0|83.488|96.179|1,411.136|
|OSEHS|Sampling and search|367.89|4,194.055|1/1|100.0%|0.277|21.039|2,103.859|33.531|0|0|0|0|126.463|573.636|1,356.567|
|BiRRT_HCR|Geometric|376.36|4,269.964|30/30|100.0%|0.178|42.021|4,202.139|55.780|0|0|0|0|2.604|0.096|9.345|
|HJBA|Sampling and search|450.60|4,935.401|30/30|100.0%|49.618|20.460|2,045.963|32.870|0|2|0|667.979|125.970|165.896|1,896.723|
|HOPE|Learning-based|602.60|6,297.939|29/30|96.7%|4.426|20.920|2,091.990|41.600|0|2|0|692.024|172.002|369.732|2,930.591|
|Sinusoid_RTR|Geometric|613.42|6,394.880|30/30|100.0%|1.047|62.634|6,263.435|92.142|0|0|0|0|17.022|2.62e-05|22.280|
|LIOM|Numerical optimization|872.66|8,718.617|1/1|100.0%|45.766|72.657|7,265.692|134.516|0|0|0|0|128.576|60.611|1,129.221|
|LamirauxSmooth|Geometric|984.14|9,717.880|30/30|100.0%|1.151|95.288|9,528.769|185.496|0|0|0|0|0.197|0.334|3.084|
|WGRRT|Sampling and search|1,129.42|11,020.114|30/30|100.0%|2.731|26.422|2,642.166|44.105|0|3|0|1,003.751|186.975|381.512|6,761.605|
|RRTStarConnect|Sampling and search|1,237.15|11,985.769|30/30|100.0%|0.040|22.554|2,255.396|36.794|0|4|0|1,340.896|96.571|152.061|8,104.051|
|BL_Dijkstra|Sampling and search|2,684.65|24,960.752|1/1|100.0%|25.113|28.691|2,869.077|43.547|0|1|0|10,032.995|175.933|969.912|10,869.288|
|SmoothBiRRT|Sampling and search|8,812.32|79,887.382|27/30|90.0%|36.560|31.173|3,117.252|49.807|0|12|0|4,493.724|1,230.758|1,056.755|69,939.086|
|GuidanceRules|Knowledge-based|—|—|0/1|0.0%|0.002|—|—|—|0|—|—|—|—|—|—|
|FeedbackParking|Simulation-based|—|—|0/1|0.0%|0.043|—|—|—|0|—|—|—|—|—|—|
|GraphBellman|Sampling and search|—|—|0/1|0.0%|26.399|—|—|—|0|—|—|—|—|—|—|

[Case data](cases/Case07.mat) · [Plot data](figures/data/HA_CG_07_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-08)

### Case 08

**Post enclosure · protected parking pocket.** Six separate posts surround the pocket. The gaps remain open, so the path of a vehicle corner matters as much as the rear-axle path.

![Case 08. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-08.png)

**Case reference cost 1,342.498** · IndirectOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Stalled|Contact cost|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|IndirectOCP|Numerical optimization|**0**|1,342.498|1/1|100.0%|12.649|13.043|1,304.254|33.336|0|0|0|0|1.321|0.085|3.502|
|SE2_NMPC|Numerical optimization|4.23|1,399.344|1/1|100.0%|41.974|12.366|1,236.619|33.219|0|0|0|0|4.837|11.918|112.751|
|HyperplaneOCP|Numerical optimization|15.53|1,550.998|1/1|100.0%|27.178|12.429|1,242.913|31.971|0|0|0|0|7.411|12.516|256.186|
|VPF|Numerical optimization|24.45|1,670.789|1/1|100.0%|7.196|15.906|1,590.623|29.574|0|0|0|0|2.802|8.405|39.385|
|AnytimePSRO|Numerical optimization|31.74|1,768.636|1/1|100.0%|4.097|14.586|1,458.629|32.372|0|0|0|0|13.197|50.684|213.755|
|TriangleArea|Numerical optimization|37.08|1,840.357|1/1|100.0%|10.404|14.545|1,454.465|35.456|0|0|0|0|18.852|50.166|281.417|
|BOMP|Numerical optimization|44.62|1,941.543|1/1|100.0%|17.342|18.548|1,854.811|24.675|0|0|0|0|0.768|0.238|61.050|
|STC|Numerical optimization|66.85|2,239.966|1/1|100.0%|3.246|14.764|1,476.359|35.646|0|0|0|0|68.069|183.101|476.791|
|TEB|Sampling and search|82.09|2,444.515|30/30|100.0%|36.505|23.890|2,389.029|35.920|0|0|0|0|0.683|0.420|18.463|
|LIOM|Numerical optimization|84.45|2,476.242|1/1|100.0%|15.330|22.719|2,271.924|33.386|0|0|0|0|71.271|15.377|84.284|
|HA&#42;+CG|Sampling and search|87.09|2,511.622|1/1|100.0%|0.584|24.088|2,408.834|36.213|0|0|0|0|2.477|0.441|63.657|
|SLiFS|Numerical optimization|113.26|2,863.018|1/1|100.0%|31.373|26.707|2,670.728|22.865|0|0|0|0|21.550|9.943|137.932|
|TPCKC|Numerical optimization|134.65|3,150.144|1/1|100.0%|30.014|12.534|1,253.394|32.336|0|0|0|0|116.040|72.536|1,675.837|
|BiRRT_HC|Geometric|143.07|3,263.162|30/30|100.0%|0.017|31.919|3,191.897|52.826|0|0|0|0|2.314|1.637|14.487|
|DPGrid|Sampling and search|144.52|3,282.738|1/1|100.0%|75.053|30.079|3,007.858|41.311|0|0|0|0|7.300|0.326|225.944|
|TDR_OBCA|Numerical optimization|146.43|3,308.315|1/1|100.0%|23.286|24.028|2,402.827|27.483|0|0|0|0|25.292|90.016|762.697|
|BicchiTangents|Sampling and search|158.40|3,469.029|1/1|100.0%|0.190|16.647|1,664.737|29.159|0|0|0|0|156.740|140.168|1,478.226|
|CC_PRM|Geometric|175.73|3,701.695|30/30|100.0%|0.099|36.450|3,645.049|48.092|0|0|0|0|1.964|0.444|6.146|
|RTR_TTS|Geometric|192.92|3,932.457|30/30|100.0%|0.041|39.040|3,904.048|17.808|0|0|0|0|4.888|1.17e-10|5.713|
|KinoDeform|Numerical optimization|219.43|4,288.284|29/30|96.7%|3.965|42.161|4,216.062|70.797|0|0|0|0|0.672|0.107|0.645|
|BiRRT_HCR|Geometric|234.30|4,487.974|30/30|100.0%|0.055|44.148|4,414.829|60.467|0|0|0|0|2.767|0.328|9.583|
|RITP|Numerical optimization|256.12|4,780.970|1/1|100.0%|0.433|47.509|4,750.854|29.391|0|0|0|0|0.264|0.054|0.406|
|DL_IAPS_PJSO|Numerical optimization|261.10|4,847.699|1/1|100.0%|1.224|48.119|4,811.880|27.908|0|0|0|0|1.708|1.500|4.704|
|CPRM|Sampling and search|394.49|6,638.499|30/30|100.0%|8.883|62.186|6,218.610|65.789|0|0|0|0|61.467|64.018|228.614|
|LamirauxSmooth|Geometric|523.16|8,365.857|30/30|100.0%|1.282|81.701|8,170.133|148.667|0|0|0|0|8.148|1.41e-05|38.910|
|NeuralFieldParking|Simulation-based|614.93|9,597.961|1/1|100.0%|4.062|18.425|1,842.469|28.098|0|0|0|0|149.723|913.146|6,664.524|
|Sinusoid_RTR|Geometric|663.83|10,254.466|6/30|20.0%|2.111|100.335|10,033.477|173.853|0|0|0|0|1.283|2.855|42.997|
|PointPotentialOCP|Numerical optimization|749.71|11,407.337|1/1|100.0%|7.545|13.629|1,362.853|30.335|0|1|0|10,001.608|2.225|4.383|5.932|
|H_OBCA|Numerical optimization|829.71|12,481.283|1/1|100.0%|15.806|24.329|2,432.927|26.015|0|1|0|10,001.928|1.032|6.703|12.679|
|HJBA|Sampling and search|840.67|12,628.520|30/30|100.0%|57.314|26.013|2,601.286|43.395|0|13|0|4,343.346|317.856|297.874|5,024.762|
|OSEHS|Sampling and search|1,794.94|25,439.511|1/1|100.0%|11.883|18.316|1,831.562|28.180|0|0|0|0|436.823|2,479.524|20,663.423|
|BL_Dijkstra|Sampling and search|1,811.83|25,666.332|1/1|100.0%|12.509|20.679|2,067.870|25.321|0|1|0|10,035.250|269.456|73.261|13,195.174|
|SmoothBiRRT|Sampling and search|3,077.33|42,655.572|30/30|100.0%|9.359|31.783|3,178.349|51.245|0|4|0|1,345.391|2,512.451|1,789.534|33,778.602|
|HOPE|Learning-based|3,271.12|45,257.236|30/30|100.0%|0.753|24.455|2,445.456|41.336|0|0|0|0|834.144|3,130.830|38,805.469|
|LaumondRS|Geometric|3,909.61|53,828.916|30/30|100.0%|0.461|18.264|1,826.419|26.773|0|0|0|0|1,963.473|3,164.041|46,848.210|
|RRTStarConnect|Sampling and search|8,511.61|115,610.629|30/30|100.0%|0.053|27.544|2,754.389|45.832|0|2|0|674.488|1,656.529|2,271.018|108,208.373|
|WGRRT|Sampling and search|9,029.14|122,558.476|30/30|100.0%|0.116|32.139|3,213.873|51.812|0|4|0|1,338.721|2,133.826|3,591.151|112,229.092|
|GuidanceRules|Knowledge-based|—|—|0/1|0.0%|0.021|—|—|—|1|—|—|—|—|—|—|
|DFTPAV_Path|Numerical optimization|—|—|0/1|0.0%|4.804|—|—|—|0|—|—|—|—|—|—|
|FeedbackParking|Simulation-based|—|—|0/1|0.0%|12.986|—|—|—|0|—|—|—|—|—|—|
|GraphBellman|Sampling and search|—|—|0/1|0.0%|18.130|—|—|—|0|—|—|—|—|—|—|
|Eta3|Numerical optimization|—|—|0/1|0.0%|55.811|—|—|—|0|—|—|—|—|—|—|
|BIAGT|Sampling and search|—|—|0/1|0.0%|97.059|—|—|—|0|—|—|—|—|—|—|

[Case data](cases/Case08.mat) · [Plot data](figures/data/HA_CG_08_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-09)

### Case 09

**Pillar choice · two-sided parking approach.** A pillar interrupts the approach to a curbside slot. The open apron allows approaches on either side of the pillar.

![Case 09. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-09.png)

**Case reference cost 2,044.414** · BOMP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Stalled|Contact cost|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|BOMP|Numerical optimization|**0**|2,044.414|1/1|100.0%|93.526|18.344|1,834.380|13.578|0|0|0|0|0.204|0.024|196.228|
|VPF|Numerical optimization|16.44|2,380.523|1/1|100.0%|28.645|22.838|2,283.850|42.054|0|0|0|0|4.910|2.409|47.300|
|DPGrid|Sampling and search|22.24|2,499.163|1/1|100.0%|88.662|23.847|2,384.670|25.614|0|0|0|0|2.934|1.809|84.136|
|SLiFS|Numerical optimization|43.15|2,926.560|1/1|100.0%|42.397|26.976|2,697.626|38.621|0|0|0|0|26.888|11.159|152.267|
|BicchiTangents|Sampling and search|80.19|3,683.804|1/1|100.0%|0.228|14.736|1,473.608|24.147|0|0|0|0|37.273|169.904|1,978.873|
|KinoDeform|Numerical optimization|84.87|3,779.582|29/30|96.7%|5.681|37.216|3,721.607|55.614|0|0|0|0|1.071|0.124|1.165|
|STC|Numerical optimization|91.19|3,908.727|1/1|100.0%|28.252|33.620|3,362.020|87.062|0|0|0|0|33.490|17.525|408.631|
|BiRRT_HC|Geometric|97.80|4,043.876|30/30|100.0%|0.035|39.578|3,957.789|65.374|0|0|0|0|0.926|0.595|19.192|
|TEB|Sampling and search|98.45|4,057.208|30/30|100.0%|49.926|39.869|3,986.874|51.027|0|0|0|0|2.548|0.381|16.377|
|HA&#42;+CG|Sampling and search|101.36|4,116.534|1/1|100.0%|23.381|40.584|4,058.368|51.928|0|0|0|0|0.524|0.033|5.682|
|LIOM|Numerical optimization|122.26|4,543.942|1/1|100.0%|89.277|38.905|3,890.529|99.436|0|0|0|0|80.103|11.459|462.415|
|CC_PRM|Geometric|136.18|4,828.465|30/30|100.0%|0.224|47.601|4,760.058|57.430|0|0|0|0|1.893|0.209|8.874|
|BiRRT_HCR|Geometric|177.25|5,668.222|30/30|100.0%|0.120|55.766|5,576.624|72.447|0|0|0|0|3.143|0.154|15.855|
|DL_IAPS_PJSO|Numerical optimization|195.78|6,046.951|1/1|100.0%|38.889|59.999|5,999.902|39.419|0|0|0|0|0.979|0.795|5.856|
|RITP|Numerical optimization|197.08|6,073.645|1/1|100.0%|23.357|60.319|6,031.890|40.717|0|0|0|0|0.408|0.030|0.600|
|CPRM|Sampling and search|215.51|6,450.237|30/30|100.0%|20.499|60.699|6,069.940|63.709|0|0|0|0|72.795|71.228|172.565|
|H_OBCA|Numerical optimization|489.27|12,044.771|1/1|100.0%|28.874|19.962|1,996.235|26.812|0|1|0|10,002.750|2.182|4.332|12.461|
|AnytimePSRO|Numerical optimization|508.89|12,448.206|1/1|100.0%|26.379|19.820|1,982.015|28.599|0|1|0|10,001.512|36.459|55.308|344.313|
|TriangleArea|Numerical optimization|518.70|12,648.780|1/1|100.0%|26.246|20.105|2,010.506|32.677|0|1|0|10,000.099|89.671|88.635|427.192|
|Sinusoid_RTR|Geometric|590.14|14,109.337|9/30|30.0%|4.119|137.581|13,758.089|267.344|0|0|0|0|2.182|1.307|80.415|
|RTR_TTS|Geometric|897.60|20,395.149|20/30|66.7%|6.867|201.328|20,132.776|219.719|0|0|0|0|1.337|0.415|40.901|
|HJBA|Sampling and search|1,034.78|23,199.519|30/30|100.0%|52.821|19.268|1,926.786|31.734|0|23|0|7,769.052|84.715|268.468|13,118.765|
|BL_Dijkstra|Sampling and search|1,318.17|28,993.360|1/1|100.0%|21.489|15.993|1,599.281|24.804|0|1|0|10,115.305|255.391|108.785|16,889.793|
|NeuralFieldParking|Simulation-based|1,342.24|29,485.358|1/1|100.0%|8.049|50.029|5,002.880|86.574|0|1|0|10,254.649|642.749|7.979|13,490.526|
|BIAGT|Sampling and search|1,461.16|31,916.500|1/1|100.0%|12.522|38.688|3,868.781|62.515|0|1|0|10,158.730|1,386.114|899.488|15,540.872|
|LaumondRS|Geometric|2,263.88|48,327.432|30/30|100.0%|23.230|30.600|3,060.000|48.964|0|30|0|10,375.641|263.551|449.809|34,129.466|
|SmoothBiRRT|Sampling and search|2,326.17|49,600.890|23/30|76.7%|40.837|35.601|3,560.070|58.473|0|11|0|4,850.448|1,743.446|1,201.360|38,187.094|
|LamirauxSmooth|Geometric|2,726.24|57,779.968|30/30|100.0%|89.382|541.740|54,174.021|3,431.267|0|0|0|0|0.665|0.158|173.857|
|OSEHS|Sampling and search|2,909.32|61,523.000|1/1|100.0%|4.682|18.226|1,822.556|29.414|0|1|0|10,260.676|1,418.987|3,185.482|44,805.884|
|HOPE|Learning-based|3,357.52|70,685.932|29/30|96.7%|14.976|550.349|55,034.858|1,476.243|0|11|0|3,814.730|1,287.084|906.508|8,166.508|
|RRTStarConnect|Sampling and search|4,677.70|97,675.975|30/30|100.0%|0.077|32.708|3,270.811|53.187|0|22|0|7,451.268|1,987.707|1,935.177|82,977.826|
|WGRRT|Sampling and search|5,257.85|109,536.678|30/30|100.0%|0.826|48.010|4,801.037|79.395|0|27|0|9,147.333|4,511.796|2,809.997|88,187.120|
|GuidanceRules|Knowledge-based|—|—|0/1|0.0%|0.018|—|—|—|1|—|—|—|—|—|—|
|FeedbackParking|Simulation-based|—|—|0/1|0.0%|0.168|—|—|—|0|—|—|—|—|—|—|
|GraphBellman|Sampling and search|—|—|0/1|0.0%|24.367|—|—|—|0|—|—|—|—|—|—|
|DFTPAV_Path|Numerical optimization|—|—|0/1|0.0%|32.411|—|—|—|0|—|—|—|—|—|—|
|IndirectOCP|Numerical optimization|—|—|0/1|0.0%|61.266|—|—|—|0|—|—|—|—|—|—|
|TPCKC|Numerical optimization|—|—|0/1|0.0%|81.908|—|—|—|0|—|—|—|—|—|—|
|HyperplaneOCP|Numerical optimization|—|—|0/1|0.0%|114.563|—|—|—|0|—|—|—|—|—|—|
|TDR_OBCA|Numerical optimization|—|—|0/1|0.0%|115.309|—|—|—|0|—|—|—|—|—|—|
|SE2_NMPC|Numerical optimization|—|—|0/1|0.0%|115.383|—|—|—|0|—|—|—|—|—|—|
|Eta3|Numerical optimization|—|—|0/1|0.0%|118.571|—|—|—|0|—|—|—|—|—|—|
|PointPotentialOCP|Numerical optimization|—|—|0/1|0.0%|120.926|—|—|—|0|—|—|—|—|—|—|

[Case data](cases/Case09.mat) · [Plot data](figures/data/HA_CG_09_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-10)

### Case 10

**Wall-side bay · parking at aisle end.** A side wall bounds the bay at the end of the aisle. The goal leaves about 0.51 m behind the vehicle at the back wall.

![Case 10. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-10.png)

**Case reference cost 1,191.544** · IndirectOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Stalled|Contact cost|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|IndirectOCP|Numerical optimization|**0**|1,191.544|1/1|100.0%|33.560|11.671|1,167.077|21.472|0|0|0|0|0.492|0.034|2.470|
|TPCKC|Numerical optimization|5.12|1,252.551|1/1|100.0%|84.611|11.481|1,148.091|18.299|0|0|0|0|14.021|2.424|69.716|
|VPF|Numerical optimization|32.62|1,580.166|1/1|100.0%|17.269|15.081|1,508.070|27.022|0|0|0|0|1.639|3.743|39.693|
|AnytimePSRO|Numerical optimization|40.02|1,668.443|1/1|100.0%|18.038|15.249|1,524.898|17.200|0|0|0|0|9.572|3.863|112.910|
|TriangleArea|Numerical optimization|100.44|2,388.300|1/1|100.0%|20.260|15.197|1,519.690|32.588|0|0|0|0|8.698|5.800|821.525|
|DPGrid|Sampling and search|123.20|2,659.571|1/1|100.0%|5.951|24.905|2,490.466|22.783|0|0|0|0|1.669|1.611|143.042|
|SLiFS|Numerical optimization|147.40|2,947.828|1/1|100.0%|33.862|26.691|2,669.128|42.679|0|0|0|0|12.617|3.571|219.833|
|DFTPAV_Path|Numerical optimization|149.44|2,972.133|1/1|100.0%|25.067|29.210|2,921.001|34.904|0|0|0|0|7.649|0.045|8.534|
|TEB|Sampling and search|190.38|3,460.013|30/30|100.0%|38.511|34.143|3,414.339|35.528|0|0|0|0|3.308|0.162|6.678|
|HA&#42;+CG|Sampling and search|198.82|3,560.601|1/1|100.0%|16.146|34.874|3,487.405|36.725|0|0|0|0|0.806|0.145|35.520|
|KinoDeform|Numerical optimization|241.74|4,072.027|29/30|96.7%|7.311|40.154|4,015.355|55.738|0|0|0|0|0.333|0.038|0.562|
|RITP|Numerical optimization|250.98|4,182.069|1/1|100.0%|15.962|41.578|4,157.840|23.298|0|0|0|0|0.218|0.065|0.648|
|DL_IAPS_PJSO|Numerical optimization|272.52|4,438.744|1/1|100.0%|16.169|44.116|4,411.618|24.327|0|0|0|0|0.145|0.167|2.487|
|CC_PRM|Geometric|351.71|5,382.313|30/30|100.0%|0.461|53.073|5,307.329|63.010|0|0|0|0|2.114|0.183|9.678|
|LamirauxSmooth|Geometric|374.35|5,652.071|30/30|100.0%|16.443|55.307|5,530.713|101.250|0|0|0|0|14.288|0.310|5.511|
|BiRRT_HC|Geometric|378.28|5,698.941|30/30|100.0%|0.039|55.728|5,572.762|93.365|0|0|0|0|2.974|0.656|29.185|
|RTR_TTS|Geometric|408.84|6,063.046|30/30|100.0%|0.032|60.272|6,027.205|25.158|0|0|0|0|5.175|3.87e-10|5.509|
|BiRRT_HCR|Geometric|507.51|7,238.717|30/30|100.0%|0.158|71.282|7,128.246|92.001|0|0|0|0|2.056|0.154|16.261|
|LIOM|Numerical optimization|578.97|8,090.249|1/1|100.0%|52.575|74.116|7,411.642|111.763|0|0|0|0|44.526|0.819|521.498|
|CPRM|Sampling and search|585.94|8,173.320|30/30|100.0%|10.080|79.271|7,927.092|81.955|0|0|0|0|3.521|5.728|155.024|
|PointPotentialOCP|Numerical optimization|862.33|11,466.547|1/1|100.0%|26.280|13.945|1,394.481|31.796|0|1|0|10,002.077|2.177|5.758|30.258|
|H_OBCA|Numerical optimization|864.62|11,493.853|1/1|100.0%|19.429|14.741|1,474.111|14.933|0|1|0|10,001.015|1.163|0.082|2.549|
|Eta3|Numerical optimization|887.07|11,761.376|1/1|100.0%|55.686|17.156|1,715.607|32.836|0|1|0|10,000.757|9.456|0.161|2.560|
|BOMP|Numerical optimization|908.37|12,015.198|1/1|100.0%|57.967|19.071|1,907.058|12.906|0|1|0|10,001.466|0.204|0.015|93.550|
|Sinusoid_RTR|Geometric|975.91|12,819.927|8/30|26.7%|6.141|125.504|12,550.391|204.416|0|0|0|0|3.413|0.457|61.250|
|TDR_OBCA|Numerical optimization|980.90|12,879.397|1/1|100.0%|40.237|26.214|2,621.415|20.480|0|1|0|10,003.011|17.182|3.502|213.808|
|LaumondRS|Geometric|1,211.96|15,632.629|30/30|100.0%|15.966|15.839|1,583.918|23.981|0|29|0|9,668.858|8.818|47.247|4,299.807|
|BicchiTangents|Sampling and search|1,380.87|17,645.256|1/1|100.0%|0.205|25.078|2,507.831|47.760|0|1|0|10,006.006|13.938|62.059|5,007.661|
|BIAGT|Sampling and search|1,584.32|20,069.388|1/1|100.0%|3.717|15.241|1,524.085|23.974|0|1|0|10,033.943|347.843|999.288|7,140.256|
|NeuralFieldParking|Simulation-based|1,715.14|21,628.166|1/1|100.0%|7.340|24.400|2,440.000|37.897|0|1|0|10,021.188|90.193|404.635|8,634.254|
|HJBA|Sampling and search|1,898.07|23,807.913|30/30|100.0%|51.342|18.274|1,827.419|27.664|0|30|0|10,039.571|185.965|185.390|11,541.904|
|HOPE|Learning-based|2,714.16|33,531.935|24/30|80.0%|20.865|53.980|5,397.982|102.915|0|12|0|5,024.743|1,191.798|1,767.607|20,046.890|
|RRTStarConnect|Sampling and search|3,561.33|43,626.394|30/30|100.0%|0.112|40.013|4,001.298|65.813|0|11|0|3,685.529|147.319|263.710|35,462.726|
|WGRRT|Sampling and search|3,778.13|46,209.593|29/30|96.7%|3.754|37.321|3,732.134|60.262|0|23|0|8,010.331|3,136.887|1,083.982|30,185.998|
|SmoothBiRRT|Sampling and search|6,300.74|76,267.634|12/30|40.0%|75.445|34.270|3,426.999|53.144|0|7|0|5,899.250|1,332.671|1,872.419|63,683.151|
|BL_Dijkstra|Sampling and search|13,939.64|167,288.456|1/1|100.0%|7.598|18.421|1,842.070|20.791|0|1|0|10,139.038|2,370.252|4,044.017|148,872.288|
|GuidanceRules|Knowledge-based|—|—|0/1|0.0%|0.017|—|—|—|1|—|—|—|—|—|—|
|FeedbackParking|Simulation-based|—|—|0/1|0.0%|14.176|—|—|—|0|—|—|—|—|—|—|
|GraphBellman|Sampling and search|—|—|0/1|0.0%|23.417|—|—|—|0|—|—|—|—|—|—|
|STC|Numerical optimization|—|—|0/1|0.0%|24.779|—|—|—|0|—|—|—|—|—|—|
|OSEHS|Sampling and search|—|—|0/1|0.0%|97.039|—|—|—|0|—|—|—|—|—|—|
|SE2_NMPC|Numerical optimization|—|—|0/1|0.0%|107.035|—|—|—|0|—|—|—|—|—|—|
|HyperplaneOCP|Numerical optimization|—|—|0/1|0.0%|107.588|—|—|—|0|—|—|—|—|—|—|

[Case data](cases/Case10.mat) · [Plot data](figures/data/HA_CG_10_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-11)

### Case 11

**Tandem carport · rear position parking.** The target lies behind an occupied tandem space. Four roof-support columns constrain the approach along the sides of the carport.

![Case 11. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-11.png)

**Case reference cost 912.149** · IndirectOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Stalled|Contact cost|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|IndirectOCP|Numerical optimization|**0**|912.149|1/1|100.0%|11.376|8.872|887.184|22.470|0|0|0|0|1.522|0.066|0.907|
|HyperplaneOCP|Numerical optimization|0.07|912.802|1/1|100.0%|80.283|8.734|873.358|21.241|0|0|0|0|1.395|2.984|13.824|
|TPCKC|Numerical optimization|11.00|1,012.529|1/1|100.0%|55.761|8.929|892.874|21.181|0|0|0|0|14.498|1.114|82.862|
|H_OBCA|Numerical optimization|27.17|1,160.004|1/1|100.0%|14.677|11.387|1,138.653|16.219|0|0|0|0|2.076|0.303|2.752|
|AnytimePSRO|Numerical optimization|29.87|1,184.628|1/1|100.0%|15.356|10.622|1,062.190|19.549|0|0|0|0|28.728|19.037|55.124|
|TriangleArea|Numerical optimization|30.54|1,190.681|1/1|100.0%|5.999|10.503|1,050.298|23.332|0|0|0|0|32.236|29.506|55.309|
|Eta3|Numerical optimization|33.97|1,222.026|1/1|100.0%|16.391|11.963|1,196.271|21.175|0|0|0|0|1.742|0.233|2.605|
|BOMP|Numerical optimization|42.78|1,302.410|1/1|100.0%|7.727|12.557|1,255.723|17.271|0|0|0|0|1.086|0.194|28.135|
|VPF|Numerical optimization|52.47|1,390.716|1/1|100.0%|25.592|13.521|1,352.113|20.919|0|0|0|0|1.091|4.991|11.602|
|BicchiTangents|Sampling and search|117.01|1,979.431|1/1|100.0%|0.220|13.614|1,361.354|24.155|0|0|0|0|73.448|11.148|509.326|
|TEB|Sampling and search|145.32|2,237.719|30/30|100.0%|29.646|22.092|2,209.160|23.724|0|0|0|0|2.402|0.067|2.365|
|RTR_TTS|Geometric|145.77|2,241.815|30/30|100.0%|0.059|22.005|2,200.503|25.764|0|0|0|0|4.672|4.38e-08|10.876|
|HA&#42;+CG|Sampling and search|149.36|2,274.550|1/1|100.0%|0.852|22.434|2,243.368|24.111|0|0|0|0|0.906|0.065|6.099|
|Sinusoid_RTR|Geometric|180.02|2,554.169|30/30|100.0%|0.331|24.892|2,489.172|35.401|0|0|0|0|1.309|0.704|27.583|
|TDR_OBCA|Numerical optimization|184.87|2,598.461|1/1|100.0%|9.272|23.303|2,330.278|20.816|0|0|0|0|27.844|15.728|203.795|
|DPGrid|Sampling and search|205.73|2,788.685|1/1|100.0%|22.634|25.662|2,566.170|25.271|0|0|0|0|0.040|0.006|197.198|
|SLiFS|Numerical optimization|207.86|2,808.185|1/1|100.0%|13.157|26.210|2,621.029|59.106|0|0|0|0|22.973|0.657|104.420|
|NeuralFieldParking|Simulation-based|244.27|3,140.257|1/1|100.0%|4.323|18.601|1,860.080|30.963|0|0|0|0|150.473|161.607|937.135|
|OSEHS|Sampling and search|271.50|3,388.603|1/1|100.0%|0.719|19.377|1,937.740|30.603|0|0|0|0|170.432|446.358|803.470|
|KinoDeform|Numerical optimization|273.41|3,406.052|25/30|83.3%|10.762|33.526|3,352.571|52.327|0|0|0|0|0.520|0.233|0.400|
|RITP|Numerical optimization|292.06|3,576.186|1/1|100.0%|1.042|35.535|3,553.475|19.270|0|0|0|0|1.128|2.070|0.243|
|BiRRT_HC|Geometric|395.51|4,519.754|30/30|100.0%|0.033|44.225|4,422.480|76.632|0|0|0|0|1.353|1.146|18.143|
|CC_PRM|Geometric|404.36|4,600.515|30/30|100.0%|0.143|45.316|4,531.615|58.582|0|0|0|0|2.109|0.305|7.904|
|DL_IAPS_PJSO|Numerical optimization|416.39|4,710.221|1/1|100.0%|1.127|46.816|4,681.591|20.785|0|0|0|0|3.911|3.223|0.711|
|CPRM|Sampling and search|420.50|4,747.779|30/30|100.0%|9.525|44.530|4,452.981|46.198|0|0|0|0|17.201|17.176|214.223|
|BiRRT_HCR|Geometric|560.48|6,024.548|30/30|100.0%|0.095|59.306|5,930.584|77.378|0|0|0|0|3.021|0.268|13.298|
|LamirauxSmooth|Geometric|1,076.03|10,727.128|30/30|100.0%|2.377|105.001|10,500.076|205.527|0|0|0|0|0.148|0.159|21.217|
|PointPotentialOCP|Numerical optimization|1,302.16|12,789.757|1/1|100.0%|11.509|27.638|2,763.780|13.980|0|1|0|10,001.591|4.672|1.895|3.840|
|BIAGT|Sampling and search|1,327.08|13,017.135|1/1|100.0%|0.161|25.369|2,536.854|43.028|0|1|0|10,024.408|39.071|3.088|370.686|
|LaumondRS|Geometric|1,420.71|13,871.112|30/30|100.0%|0.951|15.248|1,524.764|22.853|0|30|0|10,003.898|8.774|40.186|2,270.638|
|BL_Dijkstra|Sampling and search|1,909.62|18,330.745|1/1|100.0%|19.079|12.400|1,240.000|17.467|0|1|0|10,055.721|570.005|176.081|6,271.471|
|SmoothBiRRT|Sampling and search|5,257.29|48,866.492|30/30|100.0%|7.753|28.897|2,889.673|46.376|0|8|0|2,674.905|398.906|581.758|42,274.874|
|HJBA|Sampling and search|5,445.06|50,579.164|30/30|100.0%|56.545|27.927|2,792.712|47.293|0|24|0|8,028.082|1,150.796|515.345|38,044.937|
|HOPE|Learning-based|6,300.49|58,381.971|28/30|93.3%|8.083|187.607|18,760.712|476.976|1|18|0|6,446.323|572.102|784.625|31,341.233|
|WGRRT|Sampling and search|7,532.68|69,621.422|28/30|93.3%|6.081|36.567|3,656.656|59.749|0|26|0|9,468.053|2,578.901|2,843.382|51,014.682|
|RRTStarConnect|Sampling and search|82,317.23|751,767.761|30/30|100.0%|0.085|32.031|3,203.130|51.701|0|21|0|7,105.185|3,243.606|3,761.268|734,402.871|
|GuidanceRules|Knowledge-based|—|—|0/1|0.0%|0.002|—|—|—|0|—|—|—|—|—|—|
|FeedbackParking|Simulation-based|—|—|0/1|0.0%|4.493|—|—|—|0|—|—|—|—|—|—|
|STC|Numerical optimization|—|—|0/1|0.0%|15.165|—|—|—|0|—|—|—|—|—|—|
|GraphBellman|Sampling and search|—|—|0/1|0.0%|16.593|—|—|—|0|—|—|—|—|—|—|
|DFTPAV_Path|Numerical optimization|—|—|0/1|0.0%|23.213|—|—|—|0|—|—|—|—|—|—|
|SE2_NMPC|Numerical optimization|—|—|0/1|0.0%|94.521|—|—|—|0|—|—|—|—|—|—|
|LIOM|Numerical optimization|—|—|0/1|0.0%|101.819|—|—|—|0|—|—|—|—|—|—|

[Case data](cases/Case11.mat) · [Plot data](figures/data/HA_CG_11_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-12)

### Case 12

**Offset doorway · wall-side garage parking.** A 3.6 m opening leads into a garage. Its centerline lies 3.0 m from the wall-side target centerline, requiring lateral repositioning inside.

![Case 12. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-12.png)

**Case reference cost 1,148.482** · HyperplaneOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Stalled|Contact cost|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|HyperplaneOCP|Numerical optimization|**0**|1,148.482|1/1|100.0%|42.350|11.212|1,121.180|21.824|0|0|0|0|0.192|1.804|3.482|
|SE2_NMPC|Numerical optimization|2.13|1,172.937|1/1|100.0%|39.263|11.146|1,114.636|23.170|0|0|0|0|3.633|5.598|25.900|
|IndirectOCP|Numerical optimization|2.68|1,179.225|1/1|100.0%|26.023|11.540|1,154.036|22.130|0|0|0|0|0.376|0.106|2.577|
|H_OBCA|Numerical optimization|14.40|1,313.817|1/1|100.0%|32.560|12.938|1,293.850|16.463|0|0|0|0|1.067|0.364|2.073|
|VPF|Numerical optimization|20.17|1,380.163|1/1|100.0%|36.559|12.518|1,251.780|20.275|0|0|0|0|12.430|13.087|82.591|
|AnytimePSRO|Numerical optimization|25.03|1,435.976|1/1|100.0%|19.023|12.143|1,214.338|21.094|0|0|0|0|5.045|37.861|157.638|
|TriangleArea|Numerical optimization|31.51|1,510.356|1/1|100.0%|18.443|11.977|1,197.733|28.360|0|0|0|0|21.799|45.071|217.393|
|BOMP|Numerical optimization|62.83|1,870.118|1/1|100.0%|56.048|17.995|1,799.479|13.149|0|0|0|0|0.252|0.019|57.219|
|DFTPAV_Path|Numerical optimization|71.29|1,967.258|1/1|100.0%|19.597|19.326|1,932.590|25.195|0|0|0|0|0.139|0.405|8.928|
|LIOM|Numerical optimization|105.68|2,362.227|1/1|100.0%|51.936|21.453|2,145.318|29.733|0|0|0|0|43.877|3.803|139.496|
|TDR_OBCA|Numerical optimization|112.31|2,438.397|1/1|100.0%|40.284|20.450|2,045.021|29.609|0|0|0|0|27.299|69.849|266.620|
|DPGrid|Sampling and search|132.54|2,670.691|1/1|100.0%|27.640|25.787|2,578.735|26.356|0|0|0|0|0.629|0.202|64.769|
|SLiFS|Numerical optimization|149.38|2,864.114|1/1|100.0%|17.482|26.663|2,666.262|16.782|0|0|0|0|30.699|10.905|139.467|
|TEB|Sampling and search|184.12|3,263.039|30/30|100.0%|38.343|32.147|3,214.719|31.377|0|0|0|0|5.549|1.083|10.311|
|HA&#42;+CG|Sampling and search|186.19|3,286.874|1/1|100.0%|12.307|32.416|3,241.630|32.313|0|0|0|0|4.891|0.966|7.074|
|BiRRT_HC|Geometric|186.23|3,287.299|30/30|100.0%|0.035|32.114|3,211.355|52.699|0|0|0|0|1.050|0.434|21.761|
|KinoDeform|Numerical optimization|250.45|4,024.910|27/30|90.0%|10.101|39.606|3,960.560|62.818|0|0|0|0|0.836|0.141|0.554|
|DL_IAPS_PJSO|Numerical optimization|275.81|4,316.162|1/1|100.0%|28.524|42.871|4,287.133|20.463|0|0|0|0|3.892|2.063|2.611|
|BiRRT_HCR|Geometric|285.20|4,424.004|30/30|100.0%|0.120|43.522|4,352.170|56.716|0|0|0|0|2.972|0.076|12.070|
|CC_PRM|Geometric|331.67|4,957.620|30/30|100.0%|1.079|48.872|4,887.169|61.211|0|0|0|0|2.006|0.257|6.977|
|RITP|Numerical optimization|357.84|5,258.174|1/1|100.0%|12.191|52.288|5,228.842|24.799|0|0|0|0|1.020|3.292|0.220|
|CPRM|Sampling and search|538.80|7,336.552|28/30|93.3%|7.117|70.841|7,084.087|76.683|0|0|0|0|32.968|42.951|99.862|
|PointPotentialOCP|Numerical optimization|885.37|11,316.844|1/1|100.0%|15.359|11.742|1,174.179|28.220|0|1|0|10,000.679|14.607|19.842|79.316|
|TPCKC|Numerical optimization|886.88|11,334.088|1/1|100.0%|33.836|11.353|1,135.342|21.478|0|1|0|10,001.408|13.984|5.953|155.922|
|Eta3|Numerical optimization|932.45|11,857.536|1/1|100.0%|37.138|18.173|1,817.304|26.098|0|1|0|10,000.824|4.124|0.169|9.017|
|LamirauxSmooth|Geometric|1,093.28|13,704.586|30/30|100.0%|14.333|134.084|13,408.446|265.008|0|0|0|0|2.659|2.244|26.228|
|BicchiTangents|Sampling and search|1,639.22|19,974.688|1/1|100.0%|0.212|14.192|1,419.228|22.942|0|1|0|10,066.474|900.803|1,305.573|6,259.669|
|Sinusoid_RTR|Geometric|1,753.60|21,288.240|3/30|10.0%|5.566|206.765|20,676.465|476.150|0|0|0|0|1.427|1.336|132.862|
|BL_Dijkstra|Sampling and search|2,031.81|24,483.463|1/1|100.0%|29.621|18.928|1,892.812|29.684|0|1|0|10,100.153|712.390|21.172|11,727.252|
|NeuralFieldParking|Simulation-based|2,202.68|26,445.907|1/1|100.0%|5.270|21.965|2,196.453|37.247|0|0|0|0|1,191.463|2,393.066|20,627.678|
|BIAGT|Sampling and search|2,209.91|26,528.909|1/1|100.0%|3.208|23.126|2,312.555|37.114|0|1|0|10,064.301|880.061|1,578.513|11,656.365|
|HJBA|Sampling and search|3,348.14|39,601.288|30/30|100.0%|54.252|18.480|1,847.967|28.403|0|17|0|5,700.735|585.519|1,334.818|30,103.845|
|RRTStarConnect|Sampling and search|3,464.16|40,933.758|30/30|100.0%|0.221|24.587|2,458.701|40.625|0|15|0|5,020.358|595.435|1,067.496|31,751.143|
|WGRRT|Sampling and search|4,731.86|55,493.035|30/30|100.0%|4.167|32.481|3,248.121|51.532|0|30|0|10,122.196|2,232.573|1,522.759|38,315.853|
|RTR_TTS|Geometric|6,162.00|71,917.949|19/30|63.3%|8.927|711.283|71,128.283|742.017|0|0|0|0|1.438|0.226|45.985|
|HOPE|Learning-based|6,616.73|77,140.433|30/30|100.0%|7.328|280.752|28,075.248|622.309|0|11|0|3,672.753|1,421.554|2,111.604|41,236.966|
|SmoothBiRRT|Sampling and search|7,262.30|84,554.660|15/30|50.0%|71.390|25.813|2,581.271|41.019|0|6|0|4,029.951|1,204.384|1,540.029|75,158.005|
|LaumondRS|Geometric|9,047.23|105,054.340|30/30|100.0%|12.232|15.400|1,540.000|21.958|0|30|0|10,113.499|754.152|3,373.619|89,251.111|
|OSEHS|Sampling and search|13,984.31|161,755.742|1/1|100.0%|15.006|15.356|1,535.559|22.655|0|1|0|10,075.581|1,453.901|4,894.569|143,773.477|
|GuidanceRules|Knowledge-based|—|—|0/1|0.0%|0.002|—|—|—|0|—|—|—|—|—|—|
|FeedbackParking|Simulation-based|—|—|0/1|0.0%|9.177|—|—|—|0|—|—|—|—|—|—|
|STC|Numerical optimization|—|—|0/1|0.0%|17.451|—|—|—|0|—|—|—|—|—|—|
|GraphBellman|Sampling and search|—|—|0/1|0.0%|19.430|—|—|—|0|—|—|—|—|—|—|

[Case data](cases/Case12.mat) · [Plot data](figures/data/HA_CG_12_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes)

## Overall results

**5,301 of 5,736 calls passed the open-loop checks.** Among those accepted plans, **4,402** ran without contact. Every admitted execution ran through its final stop. [Starting states](results/initial_states.json) · [Submitted poses](results/input_checks.json) · [Gear changes and stops](results/direction_audit.json)

Read **[Loss %](scoring/README.md#ranking-and-coverage)** alongside **Success** and **Cases**. For execution time, cost and loss, first average the accepted trials in each case, then give each solved case equal weight. A case with no accepted plan reduces coverage and success. It receives no execution score. Mean loss uses each case's own reference before averaging. A low loss over a few solved cases can rank ahead of a result covering all twelve.

| Column | Meaning |
|---|---|
| Solved · Success | Accepted plans over all calls and the corresponding percentage. The 28 deterministic planners have 12 calls each. The 15 randomized planners have 360 each. |
| Cases | Number of tasks with at least one accepted plan, out of 12. |
| Clear · Stalled | Contact-free executions over accepted plans, and the number stopped early by the watchdog. A stalled execution can be contact-free. |
| Plan s · Execution s | Mean planning wall time over every call, and mean simulated time to rest over solved cases, both in seconds. |
| Mean cost · Loss % | Mean execution cost J and mean percentage loss relative to each case reference. Lower is better for both. The table is sorted by loss. |

**Survey** · ○ marks the 30 implementations whose sources include a study in the survey's 167. × marks the 13 with sources only in the wider collection of 805. Planner names link to the code.


|Planner|Family|Survey|Loss %|Mean cost|Solved|Success|Cases|Clear|Stalled|Plan s|Execution s|
|---|---|:---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|[IndirectOCP](planners/IndirectOCP)|Numerical optimization|○|**0.71**|1,071.771|9/12|75.0%|9/12|9/9|0|23.055|10.470|
|[HyperplaneOCP](planners/HyperplaneOCP)|Numerical optimization|×|2.51|1,107.112|10/12|83.3%|10/12|10/10|0|40.970|10.346|
|[SE2_NMPC](planners/SE2_NMPC)|Numerical optimization|○|3.86|1,137.036|9/12|75.0%|9/12|9/9|0|49.205|10.468|
|[VPF](planners/VPF)|Numerical optimization|○|43.00|1,638.799|12/12|100.0%|12/12|12/12|0|24.422|15.667|
|[AnytimePSRO](planners/AnytimePSRO)|Numerical optimization|×|64.55|2,283.178|12/12|100.0%|12/12|11/12|0|12.515|12.425|
|[STC](planners/STC)|Numerical optimization|×|67.79|2,093.756|7/12|58.3%|7/12|7/7|0|14.818|17.283|
|[TriangleArea](planners/TriangleArea)|Numerical optimization|○|72.39|2,382.096|12/12|100.0%|12/12|11/12|0|14.300|12.344|
|[DFTPAV_Path](planners/DFTPAV_Path)|Numerical optimization|○|84.47|2,067.175|6/12|50.0%|6/12|6/6|0|14.918|20.285|
|[TEB](planners/TEB)|Sampling and search|○|123.71|2,591.844|360/360|100.0%|12/12|360/360|0|32.389|25.518|
|[HA&#42;+CG](planners/HA_CG)|Sampling and search|○|128.10|2,641.660|12/12|100.0%|12/12|12/12|0|6.638|25.901|
|[DPGrid](planners/DPGrid)|Sampling and search|×|131.96|2,552.924|11/12|91.7%|11/12|11/11|0|30.160|23.820|
|[SLiFS](planners/SLiFS)|Numerical optimization|×|146.71|2,761.143|12/12|100.0%|12/12|12/12|0|22.040|25.947|
|[KinoDeform](planners/KinoDeform)|Numerical optimization|×|206.06|3,470.170|332/360|92.2%|12/12|332/332|0|7.546|34.156|
|[Eta3](planners/Eta3)|Numerical optimization|×|212.71|3,519.150|10/12|83.3%|10/12|8/10|0|40.858|14.873|
|[BiRRT_HC](planners/BiRRT_HC)|Geometric|○|214.93|3,599.147|359/360|99.7%|12/12|358/359|0|0.496|34.943|
|[LIOM](planners/LIOM)|Numerical optimization|○|237.32|3,785.168|11/12|91.7%|11/12|11/11|0|37.566|33.994|
|[RITP](planners/RITP)|Numerical optimization|○|243.52|4,001.934|12/12|100.0%|12/12|12/12|0|6.422|39.782|
|[DL_IAPS_PJSO](planners/DL_IAPS_PJSO)|Numerical optimization|○|262.86|4,176.416|12/12|100.0%|12/12|12/12|0|12.876|41.508|
|[CC_PRM](planners/CC_PRM)|Geometric|○|289.35|4,473.744|360/360|100.0%|12/12|360/360|0|1.522|44.053|
|[TPCKC](planners/TPCKC)|Numerical optimization|○|318.94|4,468.850|10/12|83.3%|10/12|7/10|0|50.864|10.266|
|[BiRRT_HCR](planners/BiRRT_HCR)|Geometric|×|328.06|4,849.799|340/360|94.4%|12/12|340/340|0|6.910|47.717|
|[H_OBCA](planners/H_OBCA)|Numerical optimization|○|334.57|5,599.547|12/12|100.0%|12/12|7/12|0|14.589|14.079|
|[BOMP](planners/BOMP)|Numerical optimization|○|339.01|5,068.047|12/12|100.0%|12/12|8/12|0|27.735|16.599|
|[TDR_OBCA](planners/TDR_OBCA)|Numerical optimization|○|339.16|4,993.736|11/12|91.7%|11/12|8/11|0|28.586|19.317|
|[GraphBellman](planners/GraphBellman)|Sampling and search|×|360.76|4,901.138|1/12|8.3%|1/12|1/1|0|24.121|15.014|
|[CPRM](planners/CPRM)|Sampling and search|○|379.26|5,510.993|347/360|96.4%|12/12|345/347|0|12.575|50.646|
|[FeedbackParking](planners/FeedbackParking)|Simulation-based|○|409.40|5,542.109|4/12|33.3%|4/12|4/4|0|5.923|54.222|
|[GuidanceRules](planners/GuidanceRules)|Knowledge-based|○|442.83|5,658.104|1/12|8.3%|1/12|1/1|0|0.030|12.415|
|[BicchiTangents](planners/BicchiTangents)|Sampling and search|×|537.87|7,209.152|10/12|83.3%|10/12|8/10|0|0.191|15.304|
|[PointPotentialOCP](planners/PointPotentialOCP)|Numerical optimization|○|615.07|8,035.952|9/12|75.0%|9/12|3/9|0|29.486|12.899|
|[Sinusoid_RTR](planners/Sinusoid_RTR)|Geometric|○|801.51|10,588.853|199/360|55.3%|12/12|199/199|0|3.098|102.941|
|[LamirauxSmooth](planners/LamirauxSmooth)|Geometric|○|1,057.79|14,857.915|360/360|100.0%|12/12|360/360|0|13.570|143.418|
|[RTR_TTS](planners/RTR_TTS)|Geometric|×|1,136.58|14,738.692|326/360|90.6%|12/12|326/326|0|1.978|145.679|
|[HJBA](planners/HJBA)|Sampling and search|○|2,145.46|24,802.928|360/360|100.0%|12/12|204/360|0|52.472|20.268|
|[HOPE](planners/HOPE)|Learning-based|○|2,821.21|34,652.350|349/360|96.9%|12/12|262/349|0|5.530|106.796|
|[BIAGT](planners/BIAGT)|Sampling and search|×|2,903.62|34,044.944|11/12|91.7%|11/12|4/11|0|10.089|25.025|
|[LaumondRS](planners/LaumondRS)|Geometric|○|3,082.91|37,963.769|360/360|100.0%|12/12|211/360|0|6.409|17.225|
|[BL_Dijkstra](planners/BL_Dijkstra)|Sampling and search|○|4,275.87|49,637.976|11/12|91.7%|11/12|3/11|0|19.822|19.506|
|[NeuralFieldParking](planners/NeuralFieldParking)|Simulation-based|○|5,100.18|58,312.944|12/12|100.0%|12/12|9/12|0|6.633|24.981|
|[SmoothBiRRT](planners/SmoothBiRRT)|Sampling and search|×|5,122.88|57,371.526|265/360|73.6%|11/12|185/265|0|40.286|29.253|
|[WGRRT](planners/WGRRT)|Sampling and search|○|8,137.14|95,473.484|354/360|98.3%|12/12|109/354|0|2.447|34.092|
|[RRTStarConnect](planners/RRTStarConnect)|Sampling and search|○|9,917.18|103,141.939|360/360|100.0%|12/12|231/360|0|0.359|25.473|
|[OSEHS](planners/OSEHS)|Sampling and search|○|12,833.46|145,026.640|9/12|75.0%|9/12|4/9|0|30.419|17.070|

[Back to scenes](#parking-scenes) · [Case tables](#results-by-case) · [Evaluator](#evaluator)

## Methods and publications

Each row identifies the motion-generation mechanism and links to the source by DOI. The family follows the main contribution of the paper. A method can use a numerical refinement step while belonging to another family. For example, HA&#42;+CG uses search to find a route and optimization to refine it. The [mesh list](scoring/mesh_methods.json) separately identifies all 21 implementations evaluated at 400 optimization configurations.

[Geometric](#geometric) · [Sampling and search](#sampling-and-search) · [Numerical optimization](#numerical-optimization) · [Knowledge-based](#knowledge-based) · [Simulation-based](#simulation-based) · [Learning-based](#learning-based)

### Geometric

|Planner|Survey|Mechanism|Publication|
|---|:---:|---|---|
|[BiRRT_HC](planners/BiRRT_HC)|○|Bidirectional RRT\* connects poses with hybrid-curvature steering that permits curvature jumps at gear changes.|[Holger Banzhaf et al., “Hybrid curvature steer: A novel extend function for sampling-based nonholonomic motion planning in tight environments,” IEEE International Conference on Intelligent Transportation Systems, 2017.](https://doi.org/10.1109/ITSC.2017.8317757)|
|[BiRRT_HCR](planners/BiRRT_HCR)|×|Bidirectional RRT\* uses steering curves that preserve curvature and its rate of change within each driving direction.|[Holger Banzhaf et al., “From G2 to G3 continuity: Continuous curvature rate steering functions for sampling-based nonholonomic motion planning,” IEEE Intelligent Vehicles Symposium, 2018.](https://doi.org/10.1109/IVS.2018.8500653)|
|[CC_PRM](planners/CC_PRM)|○|A directed probabilistic roadmap links sampled poses with continuous-curvature steering curves.|[Thierry Fraichard and Alexis Scheuer, “From Reeds and Shepp's to continuous-curvature paths,” IEEE Transactions on Robotics, 2004.](https://doi.org/10.1109/TRO.2004.833789)|
|[LamirauxSmooth](planners/LamirauxSmooth)|○|Canonical curves preserve continuous steering along the shared guide and allow random shortcuts when time permits.|[Florent Lamiraux and Jean-Paul Laumond, “Smooth motion planning for car-like vehicles,” IEEE Transactions on Robotics and Automation, 2001.](https://doi.org/10.1109/70.954762)|
|[LaumondRS](planners/LaumondRS)|○|Recursive subdivision fits Reeds–Shepp connections to the shared geometric guide before an optional random shortening step.|[Jean-Paul Laumond et al., “A motion planner for nonholonomic mobile robots,” IEEE Transactions on Robotics and Automation, 1994.](https://doi.org/10.1109/70.326564)|
|[RTR_TTS](planners/RTR_TTS)|×|Rotation and translation trees find a geometric route that local steering curves approximate with continuous curvature.|[Domokos Kiss and Gábor Tevesz, “Autonomous path planning for road vehicles in narrow environments: An efficient continuous curvature approach,” Journal of Advanced Transportation, 2017.](https://doi.org/10.1155/2017/2521638)|
|[Sinusoid_RTR](planners/Sinusoid_RTR)|○|An RTR obstacle planner supplies intermediate poses that a three-stage sinusoidal steering law connects recursively.|[Steering law — Richard M. Murray and S. Shankar Sastry, “Steering nonholonomic systems using sinusoids,” IEEE Conference on Decision and Control, 1990.](https://doi.org/10.1109/CDC.1990.203994)<br><br>[RTR adapter — Domokos Kiss and Gábor Tevesz, “Autonomous path planning for road vehicles in narrow environments: An efficient continuous curvature approach,” Journal of Advanced Transportation, 2017.](https://doi.org/10.1155/2017/2521638)|

### Sampling and search

|Planner|Survey|Mechanism|Publication|
|---|:---:|---|---|
|[BIAGT](planners/BIAGT)|×|Two guided trees expand steering and gear choices from the start and goal to construct the static parking path.|[Yebin Wang, Emma Hansen, and Heejin Ahn, “Hierarchical planning for autonomous parking in dynamic environments,” IEEE Transactions on Control Systems Technology, 2024.](https://doi.org/10.1109/TCST.2024.3367468)|
|[BicchiTangents](planners/BicchiTangents)|×|A graph of obstacle-supported circular arcs and common tangents yields a bounded-curvature path.|[Antonio Bicchi, Giuseppe Casalino, and Corrado Santilli, “Planning shortest bounded-curvature paths for a class of nonholonomic vehicles among obstacles,” IEEE International Conference on Robotics and Automation, 1995.](https://doi.org/10.1109/ROBOT.1995.525466)|
|[BL_Dijkstra](planners/BL_Dijkstra)|○|A direction-indexed search propagates six controls, minimizing reversals and breaking ties by path length.|[Jérôme Barraquand and Jean-Claude Latombe, “Nonholonomic multibody mobile robots: Controllability and motion planning in the presence of obstacles,” Algorithmica, 1993.](https://doi.org/10.1007/BF01891837)|
|[CPRM](planners/CPRM)|○|A two-level roadmap is customized to the turning radius, checked lazily along candidate routes and smoothed with cubic B-splines when feasible.|[Guang Song and Nancy M. Amato, “Randomized motion planning for car-like robots with C-PRM,” IEEE/RSJ International Conference on Intelligent Robots and Systems, 2001.](https://doi.org/10.1109/IROS.2001.973333)|
|[DPGrid](planners/DPGrid)|×|Backward dynamic programming propagates maneuver costs over a pose grid refined near the goal.|[Georg Schildbach and Francesco Borrelli, “A dynamic programming approach for nonholonomic vehicle maneuvering in tight environments,” IEEE Intelligent Vehicles Symposium, 2016.](https://doi.org/10.1109/IVS.2016.7535379)|
|[GraphBellman](planners/GraphBellman)|×|A graph solver interpolates the Bellman value function over finite elements for forward and reverse driving modes.|[Mattia Laurini, Luca Consolini, and Marco Locatelli, “A graph-based algorithm for optimal control of switched systems: An application to car parking,” IEEE Transactions on Automatic Control, 2021.](https://doi.org/10.1109/TAC.2021.3060706)|
|[HA&#42;+CG](planners/HA_CG)|○|A hybrid A\* search connects continuous vehicle poses, then conjugate-gradient optimization smooths the path.|[Dmitri Dolgov et al., “Path planning for autonomous vehicles in unknown semi-structured environments,” International Journal of Robotics Research, 2010.](https://doi.org/10.1177/0278364909359210)|
|[HJBA](planners/HJBA)|○|Hamilton–Jacobi reachability identifies safe intermediate states for bidirectional A\* search.|[Xuemin Chi et al., “Fast path planning for autonomous vehicle parking with safety-guarantee using Hamilton-Jacobi reachability,” IEEE Transactions on Vehicular Technology, 2026.](https://doi.org/10.1109/TVT.2026.3677282)|
|[OSEHS](planners/OSEHS)|○|An orientation-aware chain of free-space circles guides a heuristic search over forward and reverse motions.|[Chao Chen, Markus Rickert, and Alois Knoll, “Path planning with orientation-aware space exploration guided heuristic search for autonomous parking and maneuvering,” IEEE Intelligent Vehicles Symposium, 2015.](https://doi.org/10.1109/IVS.2015.7225838)|
|[RRTStarConnect](planners/RRTStarConnect)|○|Two sampling trees use RRT\* rewiring and Reeds–Shepp connections to improve the path between the start and goal.|[Sebastian Klemm et al., “RRT\*-Connect: Faster, asymptotically optimal motion planning,” IEEE International Conference on Robotics and Biomimetics, 2015.](https://doi.org/10.1109/ROBIO.2015.7419012)|
|[SmoothBiRRT](planners/SmoothBiRRT)|×|A third tree smooths paths from bidirectional RRT\* and feeds improved nodes back into the search.|[Jyun-Hao Jhang, Feng-Li Lian, and Yu-Hsiang Hao, “Forward and backward motion planning for autonomous parking using smooth-feedback bidirectional rapidly-exploring random trees\* with pattern cost penalty,” IEEE International Conference on Automation Science and Engineering, 2020.](https://doi.org/10.1109/CASE48305.2020.9216968)|
|[TEB](planners/TEB)|○|The planner explores distinct route topologies and optimizes vehicle states and time intervals along each elastic band.|[Christoph Rösmann, Frank Hoffmann, and Torsten Bertram, “Integrated online trajectory planning and optimization in distinctive topologies,” Robotics and Autonomous Systems, 2017.](https://doi.org/10.1016/j.robot.2016.11.007)|
|[WGRRT](planners/WGRRT)|○|Geometric waypoints guide a bidirectional kinematic tree search, followed by graph pruning, value iteration and path shortening.|[Yebin Wang, Devesh K. Jha, and Yukiyasu Akemi, “A two-stage RRT path planner for automated parking,” IEEE International Conference on Automation Science and Engineering, 2017.](https://doi.org/10.1109/COASE.2017.8256153)|

### Numerical optimization

|Planner|Survey|Mechanism|Publication|
|---|:---:|---|---|
|[AnytimePSRO](planners/AnytimePSRO)|×|It refines trajectories within pose trust regions using triangle-area constraints and retains the lowest-cost candidate found so far.|[Xiaoming Chen et al., “An anytime trajectory optimizer for accurately parking an autonomous vehicle in tiny spaces,” IEEE Transactions on Vehicular Technology, 2025.](https://doi.org/10.1109/TVT.2025.3539446)|
|[BOMP](planners/BOMP)|○|A pseudospectral optimal control problem uses dual certificates from a lower-level separation problem to enforce obstacle clearance.|[Shenglei Shi et al., “A bilevel optimal motion planning (BOMP) model with application to autonomous parking,” International Journal of Intelligent Robotics and Applications, 2019.](https://doi.org/10.1007/s41315-019-00109-z)|
|[DFTPAV_Path](planners/DFTPAV_Path)|○|A differential-flatness formulation optimizes quintic segments, durations and gear changes, then exports the geometric path.|[Zhichao Han et al., “An efficient spatial-temporal trajectory planner for autonomous vehicles in unstructured environments,” IEEE Transactions on Intelligent Transportation Systems, 2024.](https://doi.org/10.1109/TITS.2023.3315320)|
|[DL_IAPS_PJSO](planners/DL_IAPS_PJSO)|○|Iterative anchor adjustment smooths the path before a piecewise-jerk optimization assigns speed along it.|[Jinyun Zhou et al., “Autonomous driving trajectory optimization with dual-loop iterative anchoring path smoothing and piecewise-jerk speed optimization,” IEEE Robotics and Automation Letters, 2021.](https://doi.org/10.1109/LRA.2020.3045925)|
|[Eta3](planners/Eta3)|×|The planner optimizes seventh-degree η³-splines for path length, curvature and curvature variation under clearance constraints.|[Gabriele Lini, Aurelio Piazzi, and Luca Consolini, “Multi-optimization of η³-splines for autonomous parking,” IEEE Conference on Decision and Control and European Control Conference, 2011.](https://doi.org/10.1109/CDC.2011.6161095)|
|[H_OBCA](planners/H_OBCA)|○|A hybrid A\* search initializes trajectory optimization with dual constraints enforcing separation between the vehicle and obstacles.|[Parking algorithm — Xiaojing Zhang et al., “Autonomous parking using optimization-based collision avoidance,” IEEE Conference on Decision and Control, 2018.](https://doi.org/10.1109/CDC.2018.8619433)<br><br>[Dual formulation — Xiaojing Zhang, Alexander Liniger, and Francesco Borrelli, “Optimization-based collision avoidance,” IEEE Transactions on Control Systems Technology, 2021.](https://doi.org/10.1109/TCST.2019.2949540)|
|[HyperplaneOCP](planners/HyperplaneOCP)|×|An optimal control problem places separating hyperplanes between the vehicle polygon and each obstacle.|[Jiayu Fan, Nikolce Murgovski, and Jun Liang, “Efficient optimization-based trajectory planning for unmanned systems in confined environments,” IEEE Transactions on Intelligent Transportation Systems, 2024.](https://doi.org/10.1109/TITS.2024.3436045)|
|[IndirectOCP](planners/IndirectOCP)|○|The planner solves a state–costate boundary value problem to balance maneuver duration and obstacle proximity.|[Edoardo Pagot et al., “Fast planning and tracking of complex autonomous parking maneuvers with optimal control and pseudo-neural networks,” IEEE Access, 2023.](https://doi.org/10.1109/ACCESS.2023.3330431)|
|[KinoDeform](planners/KinoDeform)|×|Two trees explore vehicle states and a variational trajectory deformation connects selected branches.|[Florent Lamiraux, Etienne Ferré, and Erwan Vallée, “Kinodynamic motion planning: Connecting exploration trees using trajectory optimization methods,” IEEE International Conference on Robotics and Automation, 2004.](https://doi.org/10.1109/robot.2004.1308894)|
|[LIOM](planners/LIOM)|○|The optimizer builds safe corridors for vehicle-covering discs and iteratively penalizes residuals in the motion and geometry equations.|[Bai Li et al., “Optimization-based trajectory planning for autonomous parking with irregularly placed obstacles: A lightweight iterative framework,” IEEE Transactions on Intelligent Transportation Systems, 2022.](https://doi.org/10.1109/TITS.2021.3109011)|
|[PointPotentialOCP](planners/PointPotentialOCP)|○|A minimum-time optimal control problem uses signed potentials to keep obstacle points outside the vehicle footprint.|[Konstantin Kondak and Günter Hommel, “Computation of time optimal movements for autonomous parking of non-holonomic mobile platforms,” IEEE International Conference on Robotics and Automation, 2001.](https://doi.org/10.1109/ROBOT.2001.933030)|
|[RITP](planners/RITP)|○|Differential flatness enables iterative polynomial path optimization with collision-driven reweighting, followed by a quintic timing law.|[Zhouheng Li et al., “A rapid iterative trajectory planning method for automated parking through differential flatness,” Robotics and Autonomous Systems, 2024.](https://doi.org/10.1016/j.robot.2024.104816)|
|[SE2_NMPC](planners/SE2_NMPC)|○|A nonlinear predictive control formulation optimizes the time step and vehicle states using rotation-aware heading differences.|[Christoph Rösmann, Artemi Makarow, and Torsten Bertram, “Online motion planning based on nonlinear model predictive control with non-Euclidean rotation groups,” European Control Conference, 2021.](https://doi.org/10.23919/ECC54610.2021.9654872)|
|[SLiFS](planners/SLiFS)|×|Successive quadratic programs linearize constraints in a lifted vehicle model and update the feasible trajectory.|[Chaoyi Sun et al., “A successive linearization in feasible set algorithm for vehicle motion planning in unstructured and low-speed scenarios,” IEEE Transactions on Intelligent Transportation Systems, 2022.](https://doi.org/10.1109/TITS.2020.3041075)|
|[STC](planners/STC)|×|The planner constructs fixed safe corridors around the initial path and constrains vehicle-covering discs to those corridors during optimization.|[Bai Li et al., “Maneuver planning for automatic parking with safe travel corridors: A numerical optimal control approach,” European Control Conference, 2020.](https://doi.org/10.23919/ECC51009.2020.9143786)|
|[TDR_OBCA](planners/TDR_OBCA)|○|A time profile and distance-based dual initialization seed a nonlinear trajectory optimization with dual collision constraints.|[Runxin He et al., “TDR-OBCA: A reliable planner for autonomous driving in free-space environment,” American Control Conference, 2021.](https://doi.org/10.23919/ACC50511.2021.9483020)|
|[TPCKC](planners/TPCKC)|○|The optimizer accumulates key obstacle constraints across successive trajectory solves.|[Zijun Guo et al., “Fast optimization-based trajectory planning with cumulative key constraints for automated parking in unstructured environments,” IEEE Transactions on Vehicular Technology, 2025.](https://doi.org/10.1109/TVT.2025.3555954)|
|[TriangleArea](planners/TriangleArea)|○|A minimum-time optimal control problem uses triangle-area inequalities to separate vehicle and obstacle polygons.|[Bai Li and Zhijiang Shao, “A unified motion planning method for parking an autonomous vehicle in the presence of irregularly placed obstacles,” Knowledge-Based Systems, 2015.](https://doi.org/10.1016/j.knosys.2015.04.016)|
|[VPF](planners/VPF)|○|Virtual protection frames and corner connectors bound the swept vehicle footprint between adjacent trajectory samples.|[Zhiming Zhang et al., “A guaranteed collision-free trajectory planning method for autonomous parking,” IET Intelligent Transport Systems, 2021.](https://doi.org/10.1049/itr2.12028)|

### Knowledge-based

|Planner|Survey|Mechanism|Publication|
|---|:---:|---|---|
|[GuidanceRules](planners/GuidanceRules)|○|A guidance rule sets a straight preparation move followed by two reverse arcs with opposite steering angles.|[Jiyuan Tan et al., “Guidance control for parallel parking tasks,” IEEE/CAA Journal of Automatica Sinica, 2020.](https://doi.org/10.1109/JAS.2019.1911855)|

### Simulation-based

|Planner|Survey|Mechanism|Publication|
|---|:---:|---|---|
|[FeedbackParking](planners/FeedbackParking)|○|Four feedback phases generate a parking maneuver relative to the aisle direction and an exit corner.|[Letian Lin and J. Jim Zhu, “Path planning for autonomous car parking,” ASME Dynamic Systems and Control Conference, 2018.](https://doi.org/10.1115/DSCC2018-9195)|
|[NeuralFieldParking](planners/NeuralFieldParking)|○|Neural activity spreads through a pose grid, guiding the vehicle toward the goal while obstacles inhibit nearby cells.|[Simon X. Yang and Max Q.-H. Meng, “Real-time collision-free motion planning of a mobile robot using a neural dynamics-based approach,” IEEE Transactions on Neural Networks, 2003.](https://doi.org/10.1109/TNN.2003.820618)|

### Learning-based

|Planner|Survey|Mechanism|Publication|
|---|:---:|---|---|
|[HOPE](planners/HOPE)|○|A reinforcement learning policy masks unsafe actions and connects to the goal with Reeds–Shepp curves.|[Mingyang Jiang et al., “HOPE: A reinforcement learning-based hybrid policy path planner for diverse parking scenarios,” IEEE Transactions on Intelligent Transportation Systems, 2025.](https://doi.org/10.1109/TITS.2025.3550417)|

## Implementation adaptations

The [configuration guide](protocol/README.md#settings-and-adaptations-by-planner) links each implementation to its defaults, numerical overrides, repeat count, charged input and collision samples. The [survey calculations](survey/README.md) reproduce Table II from these same trial records.

The [source papers](#methods-and-publications) describe the planning mechanisms. The table below records how each implementation handles these tasks. Each row links to the executable planner. The same vehicle limits, physical footprint and 1 cm planning allowance apply on every map. Settings were chosen on these twelve tasks to help the methods return usable motions and then held fixed across the maps. These results measure the implementations under those settings.

**Shared search** identifies calls charged for a stored hybrid A* search path. **400 poses** identifies the uniform time mesh used to check optimization outputs. Other methods submit their own discrete poses. See the [settings](protocol/selected_settings.json), [search records](protocol/shared_search.json) and [mesh registry](scoring/mesh_methods.json).

|Planner|Survey|Shared search|400 poses|Implementation on these tasks|
|---|:---:|:---:|:---:|---|
|[BiRRT_HC](planners/BiRRT_HC)|○|No|No|Use a curvature-rate parameter of 0.17857 and retain native curvature for path timing. Apply the common body allowance once.|
|[BiRRT_HCR](planners/BiRRT_HCR)|×|No|No|Use a curvature-rate parameter of 1.5 and check collisions every 0.04 m. Evaluate the native curvature law when assigning speed.|
|[CC_PRM](planners/CC_PRM)|○|No|No|Use up to 30,000 roadmap nodes, 24 neighbors and an endpoint sampling bias of 0.35. Pass native curvature to the timing stage.|
|[LamirauxSmooth](planners/LamirauxSmooth)|○|Yes|No|Supply the geometric guide at 0.3 m spacing. Apply canonical continuous-steering connections and shortcut attempts to this guide.|
|[LaumondRS](planners/LaumondRS)|○|Yes|No|Supply the geometric guide at 0.3 m spacing. Fit connections recursively and preserve forward and reverse runs across arc joins.|
|[RTR_TTS](planners/RTR_TTS)|×|No|No|Allow 60 s for the geometric route and 35 s for subdivision. Sample collision checks at 0.05 m and output at 0.03 m.|
|[Sinusoid_RTR](planners/Sinusoid_RTR)|○|No|No|Use the rotation–translation guide for obstacle routing. Limit the steering parameter to 0.98 and subdivide before applying the common path clock.|
|[BIAGT](planners/BIAGT)|×|No|No|Use a 0.35 m extension, 0.04 m collision sampling and a 5 m search padding on the static map.|
|[BicchiTangents](planners/BicchiTangents)|×|No|No|Construct arcs for the common turning radius and sample the output at 0.02 m. Time connected arcs in each direction as a single run.|
|[BL_Dijkstra](planners/BL_Dijkstra)|○|No|No|Use the benchmark rear axle and steering bounds when propagating the six actions. Export the resulting poses in gear order for path timing.|
|[CPRM](planners/CPRM)|○|No|No|Use 1,200 control nodes and 24 neighbors, with up to 400 query neighbors. Time the resulting sampled curve under the vehicle limits.|
|[DPGrid](planners/DPGrid)|×|No|No|Refine to 0.1 m near the target, cap the search at 40 layers and export poses at 0.03 m spacing. Anchor the departure arc at the prescribed pose and apply angular tolerance at the internal grid join.|
|[GraphBellman](planners/GraphBellman)|×|No|No|Use 0.4 m spacing, 48 heading bins and a 0.4 s policy step. Limit the rollout to 2,000 steps.|
|[HA&#42;+CG](planners/HA_CG)|○|Yes|Yes|Refine search arcs by conjugate gradients. Match the endpoints of each gear segment by integrating the reconstructed curvature, then limit speed by steering rate, acceleration and braking.|
|[HJBA](planners/HJBA)|○|No|No|Charge the complete reachable-set and safe-candidate preparation to each attempt. Use up to eight search workers and attach one longitudinal profile per direction run.|
|[OSEHS](planners/OSEHS)|○|No|No|Sample 24 circle directions. Decrease the step factor from 0.5 to 0.0625 and enforce a minimum step of 0.015 m.|
|[RRTStarConnect](planners/RRTStarConnect)|○|No|No|Use the shared vehicle turning radius and body footprint for tree connections. Retain the original arc joins within each direction run.|
|[SmoothBiRRT](planners/SmoothBiRRT)|×|No|No|Use the 4 × 2 cover with no extra mirror allowance. Preserve third-tree smoothing and assign one speed profile per direction run.|
|[TEB](planners/TEB)|○|Yes|Yes|Build an initial finite-rate band from the search arcs, with stops at reversals. Use weights of 100,000,000 for actuator limits, 1,000,000 for dynamics and 100,000 for obstacles, with ten LM iterations per configured stage.|
|[WGRRT](planners/WGRRT)|○|No|No|Add 100 nodes per stage up to 500, using an 8 m neighborhood for the waypoint graph. Time the resulting circular primitives by direction run.|
|[AnytimePSRO](planners/AnytimePSRO)|×|Yes|Yes|Use 400 poses and a minimum interval of 0.001 s. Allow ten outer updates, retaining a completed incumbent during refinement.|
|[BOMP](planners/BOMP)|○|Yes|Yes|Warm-start both the trajectory and separation variables. Keep 31 pseudospectral nodes and interpolate to 400 uniformly timed obstacle checks.|
|[DFTPAV_Path](planners/DFTPAV_Path)|○|Yes|Yes|Reserve curvature with a factor of 0.85 and use feasibility and obstacle weights of 5,000,000 and 1,000,000. Export the path for common timing.|
|[DL_IAPS_PJSO](planners/DL_IAPS_PJSO)|○|Yes|Yes|Place guide samples at 0.05 m spacing, shrink colliding anchor regions by a factor of 0.9 and retain the piecewise-jerk speed solution. Finish at rest with the final path steering angle.|
|[Eta3](planners/Eta3)|×|Yes|Yes|Fit the spline using 399 intervals and up to 600 iterations. Pass sampled curvature to the path timing stage.|
|[H_OBCA](planners/H_OBCA)|○|Yes|Yes|Use the buffered vehicle polygon with zero additional optimizer gap. Initialize the dual collision constraints along the guide and leave the final steering angle free.|
|[HyperplaneOCP](planners/HyperplaneOCP)|×|Yes|Yes|Initialize the separating planes on a rate-bounded search path starting with straight wheels. Use 399 intervals, a free final steering angle and a 90 s native solver CPU limit.|
|[IndirectOCP](planners/IndirectOCP)|○|Yes|Yes|Fix the initial steering angle to zero in the boundary-value problem and leave terminal steering free. Stretch the gear-run starting profile by 1.15 and use barrier parameters 0.1 and 0.003.|
|[KinoDeform](planners/KinoDeform)|×|No|Yes|Set tree propagation to 0.04, limit deformation to 15 s per configured solve and export the deformation mesh for checking.|
|[LIOM](planners/LIOM)|○|Yes|Yes|Use a 4 × 2 disc cover, a finite-rate lift of the unmodified search arcs for the first corridor, 0.1 m expansion steps and up to 12 outer updates.|
|[PointPotentialOCP](planners/PointPotentialOCP)|○|Yes|Yes|Initialize the full IPOPT problem with the guide and use signed maximum potentials with a target of 1,200 obstacle samples. Enforce a stationary goal with free steering in the native solver.|
|[RITP](planners/RITP)|○|Yes|Yes|Fit separate forward and reverse segments with a maximum polynomial degree of 20. Retain the time law generated after the geometry update and the wheel angle at arrival.|
|[SE2_NMPC](planners/SE2_NMPC)|○|Yes|Yes|Initialize 399 intervals with a finite-rate steering profile. Use the rear axle, wrapped heading differences, a straight-wheel departure and a stationary goal with free steering.|
|[SLiFS](planners/SLiFS)|×|Yes|Yes|Use the 4 × 2 vehicle cover and 400 poses. Linearize obstacle constraints in the lifted model with up to 600 iterations.|
|[STC](planners/STC)|×|Yes|Yes|Fit corridors to a 4 × 2 vehicle cover, using 0.03 m expansion steps and a 3 m extent. Keep these corridors fixed during the solve.|
|[TDR_OBCA](planners/TDR_OBCA)|○|Yes|Yes|Use a strictly positive separation parameter of 0.000001 in the dual formulation with the common body allowance.|
|[TPCKC](planners/TPCKC)|○|Yes|Yes|Start each outer solve from the initial profile with the enlarged key-constraint set. Use up to 12 outer solves and a positive dual distance of 0.000001.|
|[TriangleArea](planners/TriangleArea)|○|Yes|Yes|Eliminate explicit corner variables, retain the native area margin of 0.01 and apply no additional distance margin beyond the buffered body.|
|[VPF](planners/VPF)|○|Yes|Yes|Start from a gear-run profile, impose the configured jerk limit of 20 and retain the corner connectors between consecutive protection frames.|
|[GuidanceRules](planners/GuidanceRules)|○|No|No|Fit the two reverse arcs to the requested heading with unequal arc angles. Retain the straight preparation move and the two-arc sequence.|
|[FeedbackParking](planners/FeedbackParking)|○|No|No|Express the four phases in the local aisle frame. Resample the returned gear runs at 0.001 m, retaining the native reversal points.|
|[NeuralFieldParking](planners/NeuralFieldParking)|○|No|No|Discretize heading into 36 bins, interpolate field values and cap propagation at 10,000 ticks. Prepare the neighborhood topology inside every timed call.|
|[HOPE](planners/HOPE)|○|No|No|Use the released HOPE_SAC1.pt policy on the CPU. Convert each map to the policy frame with 10 m padding and cap the rollout at 2,000 steps. Include map setup and reset in every trial.|

## Run and verify

Use Python 3.12 from the repository root. Verification of saved commands needs NumPy and SciPy. For a fresh tracking run, compile the [C controller](scoring/segment_nmpc.c) with GCC, Clang or Zig as described below.

~~~sh
python -m pip install -r scoring/requirements.txt
python verify_release.py
python verify_release.py --replay
python scoring/aggregate.py
python survey/audit.py
python survey/contrasts.py
python protocol/build_guide.py --check
python results/build_readme.py --check
~~~

The first check verifies file hashes, the planner registry, trial identifiers, cost components, case minima, losses and the tables on this page. The replay check drives the simulated vehicle with the recorded closed-loop NMPC commands for [43 individual examples](results/examples) at steps of at most 1 ms and checks scores and final pose errors. To inspect one example, replay its recorded commands. To recompute the controls, build the tracking library and use `--retrack`.

~~~sh
python scoring/evaluate.py results/examples/HA_CG_01_01.mat
python scoring/build_nmpc.py
python scoring/evaluate.py results/examples/HA_CG_01_01.mat --retrack
~~~

### Run a planner

Follow [SETUP.md](SETUP.md) for MATLAB, external solvers, compiled modules, policy weights and preprocessing. In a fresh MATLAB session at the repository root, run one trial and prepare its scoring input.

~~~matlab
[result, receipt] = RunAndExport('HA_CG',1,1,'runs');
~~~

After building the tracking library, use Python from the same directory to score the returned plan and save a replay file.

~~~sh
python scoring/evaluate.py runs/receipts/HA_CG_01_01.json --archive runs/example.mat --out runs/score.json
~~~

For all prescribed trials, use a separate output folder. First run the MATLAB commands, then the Python command.

~~~matlab
RunReconditioned('protocol/evaluated_methods.json','runs/full/native','plan');
ExportBatch('runs/full');
~~~

~~~sh
python scoring/batch.py runs/full
~~~

The batch writes new trial records and a summary inside `runs/full`. The [repeat counts](protocol/evaluated_methods.json) and [method settings](protocol/selected_settings.json) apply to all twelve cases. The settings were adapted on these cases. Reported outcomes describe these implementations and conditions. An optimizer, CPU, numerical library or random stream change may alter a rerun.

See the [license](LICENSE) and the component notices in the planner folders.

### Data behind the figures and tables

[Trial records](results/trials400.json) retain the original planner timings, inputs to the cost function and counts for both contact checks. [Method records](results/methods.json) supply the categories, citations and review membership. Each scored trial includes signed final coordinate errors and absolute wrapped heading error. Each scored trial also records whether execution stopped early. The [replay examples](results/examples) retain the reference, native direction schedule for paths, submitted collision poses and applied controls. The workbook and the README share the same results.

Run `python results/build_readme.py` to regenerate this page. With Matplotlib installed, `python figures/draw_cases.py` regenerates the twelve current case plots. The [plot files](figures/data) contain the reconstructed path (x, y, heading), the full timed reference (t, x, y, heading, speed, steering), the 400 optimization poses and timestamps, and 1,501 display samples (execution time, reference speed at matched progress, tracked speed, tracked x and y). Collision counts use the original scoring grids. Run python figures/draw_overview.py to draw the survey overview from those same paths.
