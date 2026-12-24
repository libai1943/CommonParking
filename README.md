# CommonParking

**73 planners · 12 parking tasks · 6,096 timed attempts**

[Scenes](#parking-scenes) · [Evaluator](#evaluator) · [Cost](#cost-of-a-contact-free-execution) · [Timing](#timing-and-repeatability) · [12 case tables](#results-by-case) · [Overall results](#overall-results) · [Methods and publications](#methods-and-publications) · [Adaptations](#implementation-adaptations) · [Run and verify](#run-and-verify) · [Download Excel](results/CommonParking.xlsx?raw=true)

CommonParking tests 73 planners on the same twelve static parking tasks. **Success** measures whether the planner returned an admissible open-loop solution. **Cost and loss** compare contact-free executions under a common controller. **Planning time** is reported separately for every attempt.

The [survey subset](survey/README.md) contains **47 planners** linked to the 167 studies reviewed in detail. A further **26** draw on the wider collection of 805. The [workbook](results/CommonParking.xlsx?raw=true) contains all 73 planners, with individual attempts below each case table.

## Parking scenes

![The twelve parking scenes in survey Figure 9, with gray obstacles, a green starting vehicle, a red goal and blue planned footprints.](figures/survey-fig9.png)

**Survey Fig. 9.** Read left to right, then top to bottom. Gray polygons are obstacles. Green and red arrows show the initial and target headings. The blue line traces the rear-axle midpoint. Translucent rectangles show the physical vehicle about every 0.8 m along an open-loop path produced by hybrid A\* search and conjugate-gradient smoothing (HA&#42;+CG).

The [survey figure (PDF)](figures/survey-fig9.pdf) and the [case tables](#results-by-case) use the same HA&#42;+CG trial on each map. Each case plot pairs its footprints with the reference and tracked speeds.

Choose a task to see its map, maneuver and all 73 results. The [case catalog](cases/CaseCatalog.csv) lists the exact poses and scenario sources.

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
| 3 · Execution scoring | Check the physical vehicle footprint in every simulated frame. | A contact-free run receives a cost and a loss. Any contact leaves planning success intact and excludes the whole run from quality comparisons. |

### What counts as a solution

**Success = admitted calls ÷ all calls.** Each deterministic planner runs once per task. Each randomized planner runs 30 times per task with recorded seeds. Missing, late and invalid outputs count as unsuccessful calls. Rejected calls have no execution time, cost or loss.

1. **Finish the solver stage within 100 s.** The planner must report a complete result that meets the applicable solver termination or progress criterion. A candidate left in memory after a failed solve cannot qualify on that basis alone. The [output adapter](scoring/ExportSceneReferences.m) reads the underlying solver flag when a wrapper combines convergence with a separate quality test. The trial record preserves the wrapper status and the benchmark decision. [Solver flags and dense diagnostics](results/solver_flags.json) record the underlying status when a wrapper also applies a separate quality test.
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

**Stalled** counts executions marked `progress_stalled`. The watchdog commands a stop if elapsed time in the current run exceeds max(12 s, 4 × its reference duration + 5 s) before the terminal solve. For a contact-free early stop, the score includes the actual final errors and any remaining reference distance.

### Cost of a contact-free execution

**First check for contact.** The simulator can produce the full trace before checking it. A single touching frame anywhere in the trace excludes the entire execution, including the portion before contact. Planning success and planning time stay on record. The frame counts and stop log remain available for diagnosis. An excluded run contributes no duration, cost component, total cost or loss to the tables.

**J = 100T + Smooth + Final XY + Final yaw + Track** for a contact-free run. Positions are in metres and angles in radians. Planning time appears separately.

| Column | Contribution to J | Measurement |
|---|---|---|
| 100T | 100 × T | Elapsed closed-loop simulation time to rest, in seconds. |
| Smooth | 1 × ∫(a² + v²ω²) dt + 1 × ∫φ² dt + 5 × N | All terms use **closed-loop** motion. The symbols denote acceleration a, speed v, steering rate ω and steering angle φ. N (`gear_changes`) counts speed sign changes at magnitudes of at least 0.01 m/s. |
| Final XY | 10,000 × (abs(Δx) + abs(Δy)) | Final coordinate errors relative to the task goal, evaluated at rest. |
| Final yaw | 10,000 × abs(wrap(Δθ)) | Shortest final heading error relative to the task goal. |
| Track | 10,000 × (A + G) × (1 + 10,000 r²) | Discrepancy over the recorded execution and a multiplier for the reference distance left to travel. |

**Direction counts.** The [trial records](results/trials400.json) report scheduled runs as `segment_count`. The diagnostic `executed_reversals` counts changes in speed sign after filtering numerical zeros up to 10⁻¹⁰ m/s. A short reversal can appear in the simulated motion and fall below the threshold used for N.

**Tracking.** Each simulated pose is paired with the reference at the matched progress in the active direction. Within each command, the evaluator interpolates the matched time between its two boundary values. A sums absolute triangle areas between corresponding path segments, so deviations on opposite sides cannot cancel. G is the time mean of squared position error plus (2.8 × wrapped heading error in radians)². The fraction r is the remaining reference distance beyond the last matched point divided by total reference distance.

**Endpoint error.** On a scored run, a final offset of 1 mm in one coordinate adds 10 points. A heading error of 0.001 rad adds 10 points. The executed final pose has no tolerance band or pass/fail test.

**Reference and loss.** For each task, R is the lowest individual score across all 73 planners on that task. **Loss (%) = 100 × (J − R) / R**. A run attaining R has zero loss. A dash means no score and carries no numerical weight.

### Timing and repeatability

**Planning.** Each attempt records **planning_s = seed_search_s + guidance_s + solver_stage_s**. The 100 s limit applies to the solver stage. An anytime solver targets the earlier of 100 s or twice the first-solution time. A solver overrun counts as unsuccessful and its measured time remains in the mean. Generic training, compilation, worker startup, policy loading, simulation and scoring are outside this clock. HJBA uses up to eight workers. HOPE runs inference on the CPU.

The [timing inventory](protocol/timing.json) covers all 73 planners. The 40 search-dependent methods pay for a complete search and its swept-body certificate. HJBA pays for the reachable set and safe candidates computed from each map and its start and goal. A measured input is charged once on each use, including repeated trials and unsuccessful calls. No cost is divided by the number of trials. Task-specific work done inside the timed solver is already included. The [case records](protocol/shared_search.json) give the input costs in seconds.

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

**Execution.** For a scored run, `execution_s` measures elapsed simulated time through the last physical stop. The reference clock guides tracking and can differ from elapsed simulation time. Only the chassis clock contributes to the duration term in J.

The seed is `261210000 + 100 × case_id + trial`, with indices starting at one. Some repeats coincide when a random refinement stage is never reached. Each implementation uses the same [settings](protocol/selected_settings.json) across all cases. These settings were adapted on the twelve cases. The figures and scores describe this benchmark and the recorded implementations.

[Scoring code](scoring/local_tracking.py) · [Tracker weights](scoring/tracker_settings.json) · [Reference construction](evaluation/+cpe/MakeReference.m) · [Aggregation code](scoring/aggregate.py) · [Protocol details](scoring/README.md)

## Results by case

**Ranking.** The twelve case tables and the [overall table](#overall-results) rank planners by unrounded mean **Loss %**, lowest first. Bold highlights the lowest mean loss in the table. Exact ties use higher success, then shorter mean planning time, then the planner identifier. A dash means no score. Unscored entries follow scored entries. [Ranking and coverage](scoring/README.md#ranking-and-coverage) gives an example.

**Reading a row.** Solved and Success count accepted plans over all calls. Plan s averages elapsed planning time over every call, including failures. Execution s, the five [cost components](#cost-of-a-contact-free-execution), Mean cost and Loss % average scored trials only. Open rejects counts calls rejected for contact at submitted poses. Contact runs counts accepted calls with simulated contact. Stalled counts early stops, which can overlap contact runs.

**Two examples.** In [Case 06](#case-06), SmoothBiRRT returned 24 admissible plans in 30 attempts. Four of those 24 executions touched an obstacle. The planning mean uses all 30 calls and the quality columns use 20. In [Case 09](#case-09), H_OBCA passed admission on its only call, then made contact during tracking. Its planning success is 1/1 and its quality cells show dashes.

**Case reference.** The reference above each table is the lowest-cost individual execution with no contact. A randomized planner can supply that run and still have a positive mean loss. The [workbook](results/CommonParking.xlsx?raw=true) includes individual trials below each case table.

The footprints and signed speeds use **HA&#42;+CG, trial 1** throughout. The path length follows the submitted rear-axle polyline. The blue profile is the timed reference and the dashed orange profile is the simulated response.

[01](#case-01) · [02](#case-02) · [03](#case-03) · [04](#case-04) · [05](#case-05) · [06](#case-06) · [07](#case-07) · [08](#case-08) · [09](#case-09) · [10](#case-10) · [11](#case-11) · [12](#case-12)

### Case 01

**Parallel · open slot.** Two parked cars and a curb define a nominal 7.0 m parallel slot. The vehicle starts oblique to the curb.

![Case 01. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-01.png)

**Case reference cost 1,099.850** · HyperplaneOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Stalled|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|HyperplaneOCP|Numerical optimization|**0**|1,099.850|1/1|100.0%|24.531|10.651|1,065.102|24.661|0|0|0|1.955|3.899|4.233|
|SE2_NMPC|Numerical optimization|1.02|1,111.117|1/1|100.0%|26.354|10.567|1,056.675|26.455|0|0|0|6.717|4.825|16.446|
|IndirectOCP|Numerical optimization|2.55|1,127.903|1/1|100.0%|12.951|10.986|1,098.588|25.718|0|0|0|1.368|0.096|2.134|
|VPF|Numerical optimization|21.40|1,335.176|1/1|100.0%|18.055|12.489|1,248.913|21.504|0|0|0|10.376|7.615|46.768|
|PointGap|Numerical optimization|28.43|1,412.534|1/1|100.0%|10.455|13.903|1,390.294|18.174|0|0|0|2.262|0.049|1.755|
|FanMSDF|Numerical optimization|31.67|1,448.146|1/1|100.0%|4.364|13.764|1,376.389|21.188|0|0|0|6.287|8.885|35.395|
|LianEHA|Sampling and search|34.06|1,474.445|1/1|100.0%|14.119|11.554|1,155.416|26.362|0|0|0|7.081|82.104|203.482|
|AnytimePSRO|Numerical optimization|34.93|1,484.059|1/1|100.0%|4.731|11.238|1,123.806|24.939|0|0|0|19.110|36.943|279.261|
|ReducedSeed|Numerical optimization|37.77|1,515.257|1/1|100.0%|4.598|11.064|1,106.369|26.581|0|0|0|56.739|38.305|287.264|
|TriangleArea|Numerical optimization|38.88|1,527.478|1/1|100.0%|5.480|11.047|1,104.706|26.592|0|0|0|63.720|38.310|294.151|
|GHATarget|Sampling and search|43.24|1,575.411|1/1|100.0%|2.925|14.243|1,424.285|17.331|0|0|0|18.158|6.737|108.901|
|CubicSDO|Numerical optimization|44.05|1,584.309|1/1|100.0%|6.218|15.535|1,553.545|19.838|0|0|0|1.611|6.154|3.162|
|STC|Numerical optimization|51.65|1,667.879|1/1|100.0%|4.033|11.410|1,141.024|26.233|0|0|0|56.615|68.188|375.819|
|HullLocal|Numerical optimization|54.95|1,704.206|1/1|100.0%|18.369|16.833|1,683.264|16.687|0|0|0|2.331|0.043|1.881|
|RegionInit|Numerical optimization|55.36|1,708.764|1/1|100.0%|22.836|11.286|1,128.577|26.370|0|0|0|75.801|82.030|395.987|
|Eta3|Numerical optimization|58.77|1,746.216|1/1|100.0%|16.156|17.195|1,719.482|24.547|0|0|0|0.117|0.354|1.717|
|SigPark|Numerical optimization|59.79|1,757.444|1/1|100.0%|4.905|16.063|1,606.314|18.985|0|0|0|18.543|1.199|112.403|
|HuaTunnel|Numerical optimization|60.85|1,769.064|1/1|100.0%|10.371|16.436|1,643.610|17.335|0|0|0|14.220|4.137|89.764|
|SuGlobal|Numerical optimization|61.51|1,776.391|1/1|100.0%|11.766|16.077|1,607.695|25.329|0|0|0|25.731|3.466|114.170|
|GuoStrategy|Sampling and search|71.66|1,888.026|1/1|100.0%|1.879|18.577|1,857.686|24.542|0|0|0|1.089|0.205|4.503|
|FuzzyGoal|Numerical optimization|80.15|1,981.406|1/1|100.0%|22.345|18.662|1,866.212|16.050|0|0|0|8.212|4.073|86.859|
|JuniorCG|Sampling and search|80.65|1,986.904|1/1|100.0%|7.057|19.566|1,956.582|25.219|0|0|0|1.960|0.124|3.019|
|CaoNeighbor|Numerical optimization|83.50|2,018.276|1/1|100.0%|9.405|18.909|1,890.857|17.165|0|0|0|6.113|1.396|102.744|
|WadaPPR|Geometric|86.53|2,051.504|1/1|100.0%|1.253|19.914|1,991.408|27.130|0|0|0|0.796|0.168|32.001|
|DPGrid|Sampling and search|99.77|2,197.164|1/1|100.0%|30.403|20.543|2,054.343|26.248|0|0|0|9.296|25.380|81.896|
|TDR_OBCA|Numerical optimization|99.90|2,198.622|1/1|100.0%|7.474|17.463|1,746.283|27.650|0|0|0|18.300|111.314|295.076|
|BetaPark|Geometric|104.70|2,251.434|1/1|100.0%|1.913|22.186|2,218.576|26.521|0|0|0|3.002|0.479|2.857|
|TEB|Sampling and search|109.51|2,304.252|30/30|100.0%|19.141|22.728|2,272.810|26.800|0|0|0|0.941|0.030|3.671|
|HA&#42;+CG|Sampling and search|111.57|2,326.947|1/1|100.0%|2.594|22.955|2,295.470|27.307|0|0|0|1.001|0.188|2.981|
|IPDDP|Numerical optimization|112.66|2,338.939|1/1|100.0%|2.266|21.894|2,189.357|21.252|0|0|0|19.180|7.673|101.477|
|LIOM|Numerical optimization|123.01|2,452.793|1/1|100.0%|6.151|23.080|2,307.965|25.983|0|0|0|37.812|6.376|74.658|
|SobolJoint|Sampling and search|124.62|2,470.534|1/1|100.0%|7.859|24.441|2,444.116|16.984|0|0|0|2.852|2.945|3.637|
|SLiFS|Numerical optimization|148.51|2,733.201|1/1|100.0%|24.977|26.367|2,636.719|20.015|0|0|0|6.101|0.637|69.729|
|BackCC|Sampling and search|182.03|3,101.933|1/1|100.0%|1.785|30.597|3,059.750|37.628|0|0|0|2.147|0.195|2.213|
|GearQP|Sampling and search|194.98|3,244.307|1/1|100.0%|3.883|30.493|3,049.295|18.909|0|0|0|18.341|0.312|157.449|
|KinoDeform|Numerical optimization|197.06|3,267.200|29/30|96.7%|3.979|32.078|3,207.761|58.177|0|0|0|0.608|0.173|0.481|
|BiRRT_HC|Geometric|201.47|3,315.675|30/30|100.0%|0.064|32.394|3,239.412|54.094|0|0|0|3.119|1.270|17.780|
|BiRRT_HCR|Geometric|239.50|3,734.006|30/30|100.0%|0.137|36.734|3,673.386|49.237|0|0|0|2.379|0.306|8.699|
|CC_PRM|Geometric|267.01|4,036.560|30/30|100.0%|0.229|39.784|3,978.403|49.839|0|0|0|2.727|0.385|5.205|
|ArtRef|Numerical optimization|269.75|4,066.695|1/1|100.0%|7.471|38.258|3,825.775|21.866|0|0|0|192.369|5.245|21.440|
|DL_IAPS_PJSO|Numerical optimization|273.56|4,108.568|1/1|100.0%|4.742|40.828|4,082.797|20.905|0|0|0|2.064|1.823|0.979|
|CPRM|Sampling and search|297.99|4,377.259|30/30|100.0%|17.764|36.806|3,680.649|40.652|0|0|0|86.330|119.451|450.178|
|FeedbackParking|Simulation-based|301.62|4,417.170|1/1|100.0%|4.201|42.900|4,289.982|53.282|0|0|0|31.170|23.873|18.863|
|RITP|Numerical optimization|308.72|4,495.344|1/1|100.0%|1.318|44.716|4,471.551|22.950|0|0|0|0.357|0.163|0.323|
|DirectMap|Sampling and search|325.73|4,682.381|1/1|100.0%|4.706|16.002|1,600.160|27.488|0|0|0|558.764|108.235|2,387.733|
|IMPlanner|Sampling and search|474.83|6,322.267|1/1|100.0%|0.489|17.096|1,709.573|33.432|0|0|0|42.842|157.953|4,378.467|
|AntiY|Sampling and search|557.45|7,230.959|1/1|100.0%|0.179|18.281|1,828.134|33.106|0|0|0|398.327|28.519|4,942.873|
|HOPE|Learning-based|602.02|7,721.214|30/30|100.0%|0.829|24.913|2,491.326|43.292|0|3|0|761.996|587.510|3,837.091|
|LamirauxSmooth|Geometric|683.65|8,618.950|30/30|100.0%|4.979|84.368|8,436.754|164.353|0|0|0|1.130|0.295|16.418|
|StateRoadmap|Sampling and search|788.78|9,775.229|1/1|100.0%|4.679|16.701|1,670.079|25.939|0|0|0|1,331.864|1,083.992|5,663.356|
|Sinusoid_RTR|Geometric|827.36|10,199.581|19/30|63.3%|2.863|99.404|9,940.409|203.136|0|0|0|2.832|1.448|51.756|
|SlotLoop|Knowledge-based|1,025.37|12,377.431|1/1|100.0%|0.843|24.611|2,461.061|40.366|0|0|0|1,914.881|843.946|7,117.176|
|RTR_TTS|Geometric|1,071.62|12,886.065|26/30|86.7%|2.697|127.034|12,703.394|147.614|0|0|0|1.587|0.451|33.019|
|SCPSM|Sampling and search|1,134.44|13,577.012|1/1|100.0%|0.942|28.659|2,865.916|47.458|0|0|0|1,771.276|975.560|7,916.801|
|RRTStarConnect|Sampling and search|1,314.32|15,555.389|30/30|100.0%|0.048|22.692|2,269.226|39.438|0|19|0|954.816|668.645|11,623.264|
|PrAC|Sampling and search|1,353.59|15,987.314|1/1|100.0%|0.105|19.978|1,997.781|32.463|0|0|0|1,633.707|646.072|11,677.290|
|HJBA|Sampling and search|2,430.83|27,835.361|30/30|100.0%|51.454|18.360|1,835.954|31.048|0|9|0|1,005.296|1,315.118|23,647.944|
|BIAGT|Sampling and search|3,100.26|35,198.079|1/1|100.0%|2.305|20.100|2,010.000|31.389|0|0|0|3,681.555|4,578.831|24,896.304|
|SmoothBiRRT|Sampling and search|4,564.41|51,301.473|29/30|96.7%|14.262|30.954|3,095.379|53.255|0|15|0|1,460.863|1,282.684|45,409.292|
|LaumondRS|Geometric|6,398.06|71,468.887|30/30|100.0%|1.165|17.400|1,740.000|25.197|0|0|0|817.243|3,320.879|65,565.568|
|WGRRT|Sampling and search|17,520.75|193,801.868|30/30|100.0%|0.247|40.849|4,084.875|66.445|0|19|0|3,533.704|3,709.136|182,407.708|
|NeuralFieldParking|Simulation-based|43,194.15|476,170.799|1/1|100.0%|7.840|17.200|1,720.000|24.705|0|0|0|4,601.478|4,873.525|464,951.091|
|BOMP|Numerical optimization|—|—|1/1|100.0%|9.907|—|—|—|0|1|0|—|—|—|
|H_OBCA|Numerical optimization|—|—|1/1|100.0%|10.693|—|—|—|0|1|0|—|—|—|
|OSEHS|Sampling and search|—|—|1/1|100.0%|17.521|—|—|—|0|1|0|—|—|—|
|TopoAVP|Sampling and search|—|—|1/1|100.0%|27.450|—|—|—|0|1|0|—|—|—|
|BL_Dijkstra|Sampling and search|—|—|1/1|100.0%|33.136|—|—|—|0|1|0|—|—|—|
|TPCKC|Numerical optimization|—|—|1/1|100.0%|72.522|—|—|—|0|1|0|—|—|—|
|BicchiTangents|Sampling and search|—|—|0/1|0.0%|0.193|—|—|—|0|—|—|—|—|—|
|GuidanceRules|Knowledge-based|—|—|0/1|0.0%|0.221|—|—|—|1|—|—|—|—|—|
|DFTPAV_Path|Numerical optimization|—|—|0/1|0.0%|3.997|—|—|—|0|—|—|—|—|—|
|GraphBellman|Sampling and search|—|—|0/1|0.0%|23.522|—|—|—|0|—|—|—|—|—|
|PointPotentialOCP|Numerical optimization|—|—|0/1|0.0%|97.882|—|—|—|0|—|—|—|—|—|

[Case data](cases/Case01.mat) · [Plot data](figures/data/HA_CG_01_01.npz) · [Cost key](#cost-of-a-contact-free-execution) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-02)

### Case 02

**Parallel · compact slot.** The start and goal match the first task. Shortening the nominal slot to 5.9 m reduces the space available for swinging the front end.

![Case 02. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-02.png)

**Case reference cost 1,324.214** · HyperplaneOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Stalled|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|HyperplaneOCP|Numerical optimization|**0**|1,324.214|1/1|100.0%|22.042|12.774|1,277.362|31.853|0|0|0|0.836|5.874|8.289|
|SE2_NMPC|Numerical optimization|5.40|1,395.722|1/1|100.0%|39.240|12.673|1,267.279|33.717|0|0|0|14.516|17.997|62.213|
|RegionInit|Numerical optimization|17.91|1,561.427|1/1|100.0%|40.203|13.737|1,373.656|30.607|0|0|0|33.435|16.166|107.562|
|FanMSDF|Numerical optimization|22.35|1,620.201|1/1|100.0%|17.534|15.729|1,572.852|28.274|0|0|0|1.275|8.140|9.660|
|TriangleArea|Numerical optimization|27.01|1,681.904|1/1|100.0%|16.622|14.815|1,481.502|29.274|0|0|0|35.710|17.721|117.695|
|PointGap|Numerical optimization|27.17|1,684.013|1/1|100.0%|17.006|16.555|1,655.458|24.131|0|0|0|1.616|0.279|2.528|
|ReducedSeed|Numerical optimization|29.88|1,719.944|1/1|100.0%|16.421|15.270|1,526.973|29.650|0|0|0|35.743|15.384|112.195|
|AnytimePSRO|Numerical optimization|30.95|1,734.070|1/1|100.0%|20.003|14.784|1,478.380|26.721|0|0|0|43.259|25.608|160.102|
|VPF|Numerical optimization|34.65|1,783.027|1/1|100.0%|73.764|17.362|1,736.236|26.659|0|0|0|1.054|4.860|14.218|
|STC|Numerical optimization|47.21|1,949.311|1/1|100.0%|21.900|17.302|1,730.153|56.933|0|0|0|30.811|19.161|112.253|
|SuGlobal|Numerical optimization|48.34|1,964.290|1/1|100.0%|18.122|17.503|1,750.298|26.555|0|0|0|24.720|5.076|157.640|
|HullLocal|Numerical optimization|54.17|2,041.540|1/1|100.0%|28.783|20.146|2,014.592|22.509|0|0|0|1.556|0.250|2.634|
|CubicSDO|Numerical optimization|57.69|2,088.132|1/1|100.0%|18.048|20.423|2,042.332|27.167|0|0|0|1.500|8.784|8.348|
|Eta3|Numerical optimization|60.32|2,122.983|1/1|100.0%|84.560|20.882|2,088.155|30.871|0|0|0|1.795|0.454|1.709|
|GHATarget|Sampling and search|61.39|2,137.152|1/1|100.0%|1.745|18.911|1,891.077|35.561|0|0|0|36.918|8.918|164.679|
|JuniorCG|Sampling and search|66.33|2,202.565|1/1|100.0%|15.711|21.640|2,163.963|32.050|0|0|0|1.602|0.347|4.601|
|DFTPAV_Path|Numerical optimization|66.80|2,208.748|1/1|100.0%|19.929|21.660|2,165.959|31.122|0|0|0|0.104|0.135|11.427|
|SigPark|Numerical optimization|77.07|2,344.830|1/1|100.0%|16.306|21.236|2,123.606|26.079|0|0|0|24.850|2.368|167.928|
|CaoNeighbor|Numerical optimization|80.38|2,388.575|1/1|100.0%|16.746|22.020|2,201.994|22.751|0|0|0|16.711|2.960|144.159|
|FuzzyGoal|Numerical optimization|80.97|2,396.394|1/1|100.0%|30.620|22.296|2,229.553|22.939|0|0|0|32.603|6.983|104.316|
|TEB|Sampling and search|98.12|2,623.471|30/30|100.0%|33.587|25.801|2,580.085|33.922|0|0|0|3.017|0.247|6.199|
|HA&#42;+CG|Sampling and search|101.53|2,668.739|1/1|100.0%|15.257|26.235|2,623.457|34.901|0|0|0|1.651|0.261|8.470|
|LIOM|Numerical optimization|103.89|2,699.960|1/1|100.0%|30.823|25.221|2,522.051|52.839|0|0|0|37.798|9.542|77.729|
|IPDDP|Numerical optimization|107.92|2,753.320|1/1|100.0%|15.622|25.662|2,566.169|21.295|0|0|0|41.074|13.005|111.776|
|BetaPark|Geometric|107.97|2,753.958|1/1|100.0%|14.941|27.097|2,709.730|34.268|0|0|0|5.006|1.281|3.673|
|SLiFS|Numerical optimization|110.76|2,790.964|1/1|100.0%|23.065|26.446|2,644.605|21.395|0|0|0|21.872|3.472|99.619|
|HuaTunnel|Numerical optimization|136.45|3,131.089|1/1|100.0%|26.045|28.765|2,876.530|45.939|0|0|0|26.087|13.081|169.452|
|BackCC|Sampling and search|137.26|3,141.886|1/1|100.0%|14.947|30.854|3,085.431|50.114|0|0|0|2.701|1.392|2.247|
|TopoAVP|Sampling and search|142.55|3,211.833|1/1|100.0%|13.361|31.717|3,171.680|22.952|0|0|0|0.749|8.373|8.080|
|GearQP|Sampling and search|190.56|3,847.667|1/1|100.0%|15.688|35.573|3,557.345|25.308|0|0|0|41.237|11.325|212.452|
|KinoDeform|Numerical optimization|194.60|3,901.076|15/30|50.0%|34.387|38.208|3,820.810|78.775|0|0|0|0.866|0.090|0.534|
|ArtRef|Numerical optimization|234.01|4,423.051|1/1|100.0%|20.240|43.659|4,365.937|28.164|0|0|0|5.176|4.160|19.614|
|RITP|Numerical optimization|236.05|4,450.070|1/1|100.0%|14.900|44.193|4,419.258|27.986|0|0|0|0.835|1.716|0.277|
|FeedbackParking|Simulation-based|236.19|4,451.829|1/1|100.0%|3.774|43.207|4,320.709|52.245|0|0|0|10.911|47.682|20.282|
|BiRRT_HC|Geometric|268.01|4,873.231|30/30|100.0%|5.632|47.663|4,766.268|85.671|0|1|0|3.160|1.486|16.645|
|DL_IAPS_PJSO|Numerical optimization|269.24|4,889.586|1/1|100.0%|18.492|48.538|4,853.816|27.699|0|0|0|2.780|2.971|2.320|
|SCPSM|Sampling and search|302.88|5,335.024|1/1|100.0%|7.789|32.916|3,291.591|55.873|0|0|0|167.417|1.977|1,818.166|
|CPRM|Sampling and search|344.88|5,891.142|22/30|73.3%|17.321|55.543|5,554.316|59.136|0|0|0|33.542|79.519|164.630|
|BiRRT_HCR|Geometric|388.48|6,468.545|10/30|33.3%|81.756|63.530|6,353.027|97.326|0|0|0|2.699|0.357|15.136|
|LianEHA|Sampling and search|424.48|6,945.184|1/1|100.0%|17.261|57.629|5,762.911|82.131|0|0|0|98.027|11.706|990.408|
|SlotLoop|Knowledge-based|541.13|8,489.898|1/1|100.0%|0.346|22.348|2,234.816|38.954|0|0|0|1,192.507|580.321|4,443.300|
|CC_PRM|Geometric|603.53|9,316.188|30/30|100.0%|15.257|91.359|9,135.850|172.258|0|0|0|2.924|0.396|4.759|
|HJBA|Sampling and search|709.61|10,720.933|30/30|100.0%|51.854|23.543|2,354.316|38.363|0|13|0|65.687|153.160|8,109.407|
|RRTStarConnect|Sampling and search|714.32|10,783.303|30/30|100.0%|3.547|26.813|2,681.298|44.715|0|23|0|1,213.226|565.721|6,278.344|
|IMPlanner|Sampling and search|793.22|11,828.152|1/1|100.0%|0.161|19.800|1,980.000|33.099|0|0|0|1,399.610|947.904|7,467.540|
|HOPE|Learning-based|908.38|13,353.141|30/30|100.0%|1.856|66.443|6,644.330|168.337|0|13|0|699.144|270.039|5,571.292|
|Sinusoid_RTR|Geometric|1,211.14|17,362.287|13/30|43.3%|4.442|166.312|16,631.224|508.896|0|0|0|12.938|0.921|208.308|
|LamirauxSmooth|Geometric|1,697.15|23,798.086|30/30|100.0%|20.548|232.439|23,243.851|496.410|0|0|0|2.602|3.209|52.014|
|RTR_TTS|Geometric|2,097.51|29,099.750|24/30|80.0%|2.918|288.038|28,803.759|253.976|0|0|0|2.326|1.015|38.674|
|WGRRT|Sampling and search|10,188.28|136,238.835|27/30|90.0%|1.906|55.832|5,583.199|87.379|0|26|0|1,146.448|4,808.495|124,613.314|
|BIAGT|Sampling and search|—|—|1/1|100.0%|1.487|—|—|—|0|1|0|—|—|—|
|NeuralFieldParking|Simulation-based|—|—|1/1|100.0%|12.774|—|—|—|0|1|0|—|—|—|
|LaumondRS|Geometric|—|—|30/30|100.0%|14.982|—|—|—|0|30|0|—|—|—|
|OSEHS|Sampling and search|—|—|1/1|100.0%|18.644|—|—|—|0|1|0|—|—|—|
|H_OBCA|Numerical optimization|—|—|1/1|100.0%|20.479|—|—|—|0|1|0|—|—|—|
|BOMP|Numerical optimization|—|—|1/1|100.0%|30.518|—|—|—|0|1|0|—|—|—|
|PointPotentialOCP|Numerical optimization|—|—|1/1|100.0%|31.670|—|—|—|0|1|0|—|—|—|
|TDR_OBCA|Numerical optimization|—|—|1/1|100.0%|33.021|—|—|—|0|1|0|—|—|—|
|AntiY|Sampling and search|—|—|0/1|0.0%|0.012|—|—|—|0|—|—|—|—|—|
|GuidanceRules|Knowledge-based|—|—|0/1|0.0%|0.023|—|—|—|1|—|—|—|—|—|
|PrAC|Sampling and search|—|—|0/1|0.0%|0.051|—|—|—|0|—|—|—|—|—|
|BicchiTangents|Sampling and search|—|—|0/1|0.0%|0.159|—|—|—|0|—|—|—|—|—|
|DPGrid|Sampling and search|—|—|0/1|0.0%|1.066|—|—|—|0|—|—|—|—|—|
|StateRoadmap|Sampling and search|—|—|0/1|0.0%|3.026|—|—|—|0|—|—|—|—|—|
|WadaPPR|Geometric|—|—|0/1|0.0%|3.229|—|—|—|0|—|—|—|—|—|
|DirectMap|Sampling and search|—|—|0/1|0.0%|3.446|—|—|—|0|—|—|—|—|—|
|SobolJoint|Sampling and search|—|—|0/1|0.0%|4.706|—|—|—|0|—|—|—|—|—|
|GuoStrategy|Sampling and search|—|—|0/1|0.0%|16.700|—|—|—|0|—|—|—|—|—|
|GraphBellman|Sampling and search|—|—|0/1|0.0%|23.111|—|—|—|0|—|—|—|—|—|
|BL_Dijkstra|Sampling and search|—|—|0/1|0.0%|33.815|—|—|—|0|—|—|—|—|—|
|IndirectOCP|Numerical optimization|—|—|0/1|0.0%|45.207|—|—|—|0|—|—|—|—|—|
|SmoothBiRRT|Sampling and search|—|—|0/30|0.0%|97.038|—|—|—|0|—|—|—|—|—|
|TPCKC|Numerical optimization|—|—|0/1|0.0%|114.234|—|—|—|0|—|—|—|—|—|

[Case data](cases/Case02.mat) · [Plot data](figures/data/HA_CG_02_01.npz) · [Cost key](#cost-of-a-contact-free-execution) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-03)

### Case 03

**Perpendicular · skewed neighbors.** The two neighboring vehicles are skewed relative to the bay. The rear wall limits how far the vehicle can back in while straightening.

![Case 03. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-03.png)

**Case reference cost 989.917** · IndirectOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Stalled|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|IndirectOCP|Numerical optimization|**0**|989.917|1/1|100.0%|7.761|9.695|969.523|18.296|0|0|0|0.514|0.045|1.540|
|HyperplaneOCP|Numerical optimization|0.55|995.341|1/1|100.0%|4.315|9.481|948.066|18.713|0|0|0|2.806|0.769|24.987|
|SobolJoint|Sampling and search|5.92|1,048.516|1/1|100.0%|5.849|10.291|1,029.079|15.057|0|0|0|1.888|0.103|2.388|
|PointPotentialOCP|Numerical optimization|6.21|1,051.355|1/1|100.0%|2.658|9.433|943.292|19.565|0|0|0|18.300|14.354|55.843|
|SE2_NMPC|Numerical optimization|7.50|1,064.125|1/1|100.0%|9.881|9.434|943.361|19.563|0|0|0|19.415|15.240|66.546|
|AnytimePSRO|Numerical optimization|9.12|1,080.208|1/1|100.0%|3.570|9.622|962.218|18.680|0|0|0|5.134|24.300|69.876|
|TriangleArea|Numerical optimization|10.10|1,089.931|1/1|100.0%|4.343|9.482|948.160|19.453|0|0|0|8.926|28.682|84.708|
|ReducedSeed|Numerical optimization|11.82|1,106.937|1/1|100.0%|1.456|9.484|948.429|19.457|0|0|0|6.781|28.880|103.389|
|H_OBCA|Numerical optimization|16.72|1,155.405|1/1|100.0%|2.424|11.394|1,139.382|14.186|0|0|0|0.633|0.067|1.137|
|RegionInit|Numerical optimization|16.96|1,157.767|1/1|100.0%|6.253|10.767|1,076.692|21.169|0|0|0|14.354|1.536|44.016|
|Eta3|Numerical optimization|23.33|1,220.863|1/1|100.0%|22.653|11.952|1,195.168|17.710|0|0|0|0.224|0.017|7.744|
|PointGap|Numerical optimization|28.09|1,267.948|1/1|100.0%|2.806|12.551|1,255.085|11.239|0|0|0|0.391|0.019|1.213|
|CubicSDO|Numerical optimization|29.66|1,283.484|1/1|100.0%|2.652|12.504|1,250.355|16.197|0|0|0|0.563|1.948|14.422|
|TopoAVP|Sampling and search|30.95|1,296.298|1/1|100.0%|15.450|12.831|1,283.092|11.778|0|0|0|0.345|0.019|1.064|
|SuGlobal|Numerical optimization|33.05|1,317.052|1/1|100.0%|5.798|12.538|1,253.799|13.050|0|0|0|2.414|0.716|47.072|
|FanMSDF|Numerical optimization|38.53|1,371.320|1/1|100.0%|6.368|13.044|1,304.356|20.919|0|0|0|0.795|0.222|45.028|
|SigPark|Numerical optimization|40.87|1,394.474|1/1|100.0%|3.320|13.086|1,308.646|15.153|0|0|0|2.771|1.365|66.539|
|BOMP|Numerical optimization|47.43|1,459.417|1/1|100.0%|4.796|14.284|1,428.441|12.244|0|0|0|0.230|0.018|18.483|
|BicchiTangents|Sampling and search|54.71|1,531.485|1/1|100.0%|0.172|13.403|1,340.250|17.644|0|0|0|26.076|101.473|46.042|
|TDR_OBCA|Numerical optimization|55.72|1,541.462|1/1|100.0%|1.938|14.331|1,433.082|18.297|0|0|0|10.817|0.842|78.423|
|HullLocal|Numerical optimization|56.02|1,544.514|1/1|100.0%|8.015|15.332|1,533.219|9.600|0|0|0|0.454|0.004|1.238|
|RTR_TTS|Geometric|62.95|1,613.037|30/30|100.0%|0.016|15.701|1,570.105|23.083|0|0|0|7.517|0.020|12.313|
|JuniorCG|Sampling and search|66.00|1,643.256|1/1|100.0%|0.649|16.172|1,617.155|18.905|0|0|0|0.935|0.157|6.105|
|TPCKC|Numerical optimization|72.50|1,707.633|1/1|100.0%|4.083|9.485|948.534|19.163|0|0|0|66.299|25.845|647.792|
|GuoStrategy|Sampling and search|74.66|1,728.980|1/1|100.0%|0.161|17.063|1,706.341|18.614|0|0|0|2.188|0.037|1.799|
|DPGrid|Sampling and search|78.65|1,768.527|1/1|100.0%|2.678|16.839|1,683.932|19.072|0|0|0|0.476|0.089|64.959|
|FuzzyGoal|Numerical optimization|81.09|1,792.682|1/1|100.0%|21.003|17.359|1,735.938|9.433|0|0|0|2.482|0.909|43.919|
|CaoNeighbor|Numerical optimization|82.34|1,805.035|1/1|100.0%|1.870|17.127|1,712.676|11.277|0|0|0|11.337|4.342|65.403|
|WadaPPR|Geometric|86.87|1,849.894|1/1|100.0%|0.194|18.141|1,814.113|21.016|0|0|0|7.026|2.69e-05|7.739|
|LIOM|Numerical optimization|92.47|1,905.279|1/1|100.0%|18.178|17.135|1,713.523|18.519|0|0|0|83.241|13.383|76.612|
|SLiFS|Numerical optimization|96.59|1,946.043|1/1|100.0%|7.289|18.604|1,860.352|14.459|0|0|0|12.016|1.928|57.288|
|TEB|Sampling and search|98.04|1,960.406|30/30|100.0%|23.047|19.300|1,930.034|20.221|0|0|0|0.563|0.148|9.439|
|BetaPark|Geometric|99.56|1,975.468|1/1|100.0%|0.189|19.431|1,943.144|20.576|0|0|0|3.087|0.701|7.960|
|HA&#42;+CG|Sampling and search|100.97|1,989.426|1/1|100.0%|0.397|19.414|1,941.404|20.376|0|0|0|4.424|0.335|22.887|
|IPDDP|Numerical optimization|109.81|2,076.975|1/1|100.0%|2.339|19.961|1,996.057|8.800|0|0|0|19.965|1.702|50.450|
|VPF|Numerical optimization|133.40|2,310.496|1/1|100.0%|16.537|22.756|2,275.599|14.365|0|0|0|2.867|4.075|13.591|
|StateRoadmap|Sampling and search|138.24|2,358.340|1/1|100.0%|4.999|13.293|1,329.253|19.907|0|0|0|2.375|12.118|994.687|
|SCPSM|Sampling and search|143.00|2,405.547|1/1|100.0%|0.182|19.769|1,976.855|33.148|0|0|0|10.640|4.84e-04|384.903|
|GearQP|Sampling and search|146.73|2,442.398|1/1|100.0%|0.673|22.934|2,293.396|12.993|0|0|0|25.116|17.796|93.097|
|BackCC|Sampling and search|149.11|2,465.962|1/1|100.0%|0.207|24.305|2,430.545|31.751|0|0|0|0.564|0.092|3.010|
|KinoDeform|Numerical optimization|154.38|2,518.154|30/30|100.0%|1.376|24.834|2,483.384|33.806|0|0|0|0.516|0.069|0.380|
|GHATarget|Sampling and search|183.20|2,803.453|1/1|100.0%|1.438|26.089|2,608.941|15.821|0|0|0|23.162|12.452|143.078|
|CC_PRM|Geometric|185.38|2,825.021|30/30|100.0%|0.068|27.849|2,784.859|32.932|0|0|0|1.881|0.257|5.092|
|BiRRT_HC|Geometric|189.53|2,866.111|30/30|100.0%|0.015|28.061|2,806.060|47.901|0|0|0|1.095|0.307|10.748|
|BIAGT|Sampling and search|210.62|3,074.846|1/1|100.0%|0.033|21.936|2,193.551|35.242|0|0|0|37.158|182.613|626.282|
|DirectMap|Sampling and search|211.51|3,083.725|1/1|100.0%|3.638|13.835|1,383.470|20.827|0|0|0|613.060|156.625|909.743|
|DL_IAPS_PJSO|Numerical optimization|225.40|3,221.153|1/1|100.0%|3.390|32.068|3,206.785|12.037|0|0|0|0.089|0.513|1.728|
|BiRRT_HCR|Geometric|248.09|3,445.847|30/30|100.0%|0.051|33.901|3,390.098|44.777|0|0|0|2.516|0.126|8.330|
|RITP|Numerical optimization|255.40|3,518.123|1/1|100.0%|0.219|35.008|3,500.759|15.534|0|0|0|1.293|0.352|0.184|
|HOPE|Learning-based|282.41|3,785.520|30/30|100.0%|0.951|15.604|1,560.403|25.677|0|0|0|51.451|73.080|2,074.909|
|ArtRef|Numerical optimization|295.95|3,919.593|1/1|100.0%|6.224|34.426|3,442.581|15.905|0|0|0|443.211|2.852|15.045|
|LaumondRS|Geometric|308.27|4,041.496|30/30|100.0%|0.283|13.615|1,361.467|20.353|0|0|0|228.876|534.255|1,896.544|
|AntiY|Sampling and search|345.59|4,411.012|1/1|100.0%|0.050|12.038|1,203.790|19.422|0|0|0|558.343|173.109|2,456.348|
|PrAC|Sampling and search|363.71|4,590.338|1/1|100.0%|0.048|13.202|1,320.192|19.032|0|0|0|723.033|38.550|2,489.531|
|FeedbackParking|Simulation-based|374.16|4,693.837|1/1|100.0%|4.359|46.095|4,609.518|60.707|0|0|0|1.563|0.279|21.771|
|CPRM|Sampling and search|376.10|4,713.031|30/30|100.0%|10.231|45.271|4,527.091|47.950|0|0|0|11.866|10.895|115.228|
|NeuralFieldParking|Simulation-based|388.41|4,834.857|1/1|100.0%|3.832|22.349|2,234.898|35.254|0|0|0|391.923|53.133|2,119.649|
|SlotLoop|Knowledge-based|391.83|4,868.674|1/1|100.0%|0.071|13.233|1,323.334|19.451|0|0|0|228.793|157.223|3,139.874|
|Sinusoid_RTR|Geometric|411.35|5,061.977|30/30|100.0%|0.596|49.724|4,972.374|69.651|0|0|0|2.652|0.004|17.296|
|LianEHA|Sampling and search|514.86|6,086.644|1/1|100.0%|8.270|57.344|5,734.358|47.753|0|0|0|39.676|8.377|256.481|
|HJBA|Sampling and search|569.43|6,626.822|30/30|100.0%|53.889|18.056|1,805.566|28.924|0|5|0|138.101|298.251|4,355.981|
|LamirauxSmooth|Geometric|583.18|6,762.875|30/30|100.0%|0.882|66.291|6,629.058|127.141|0|0|0|0.208|0.053|6.415|
|HuaTunnel|Numerical optimization|594.52|6,875.159|1/1|100.0%|11.237|63.827|6,382.745|49.990|0|0|0|28.311|14.893|399.220|
|RRTStarConnect|Sampling and search|695.05|7,870.295|30/30|100.0%|0.017|15.179|1,517.911|23.295|0|1|0|156.785|280.425|5,891.880|
|IMPlanner|Sampling and search|754.09|8,454.752|1/1|100.0%|0.075|22.266|2,226.551|44.730|0|0|0|1,290.650|638.074|4,254.747|
|WGRRT|Sampling and search|1,600.77|16,836.206|30/30|100.0%|2.207|44.947|4,494.729|74.959|0|24|0|120.156|227.891|11,918.471|
|SmoothBiRRT|Sampling and search|2,558.49|26,316.798|29/30|96.7%|9.732|25.538|2,553.809|42.005|0|2|0|225.655|333.958|23,161.371|
|BL_Dijkstra|Sampling and search|—|—|1/1|100.0%|10.423|—|—|—|0|1|0|—|—|—|
|GuidanceRules|Knowledge-based|—|—|0/1|0.0%|0.004|—|—|—|0|—|—|—|—|—|
|DFTPAV_Path|Numerical optimization|—|—|0/1|0.0%|9.893|—|—|—|0|—|—|—|—|—|
|GraphBellman|Sampling and search|—|—|0/1|0.0%|18.277|—|—|—|0|—|—|—|—|—|
|STC|Numerical optimization|—|—|0/1|0.0%|45.775|—|—|—|0|—|—|—|—|—|
|OSEHS|Sampling and search|—|—|0/1|0.0%|97.031|—|—|—|0|—|—|—|—|—|

[Case data](cases/Case03.mat) · [Plot data](figures/data/HA_CG_03_01.npz) · [Cost key](#cost-of-a-contact-free-execution) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-04)

### Case 04

**Angled · asymmetric mouth.** Two curbs bound an angled approach. The neighboring cars leave unequal clearance on the two sides of the entrance.

![Case 04. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-04.png)

**Case reference cost 1,042.326** · IndirectOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Stalled|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|IndirectOCP|Numerical optimization|**0**|1,042.326|1/1|100.0%|11.054|10.201|1,020.072|20.239|0|0|0|0.348|0.045|1.621|
|SE2_NMPC|Numerical optimization|1.57|1,058.694|1/1|100.0%|50.039|10.004|1,000.393|21.223|0|0|0|7.939|3.864|25.276|
|HyperplaneOCP|Numerical optimization|2.03|1,063.460|1/1|100.0%|5.931|10.068|1,006.847|19.914|0|0|0|4.160|4.365|28.173|
|VPF|Numerical optimization|7.40|1,119.491|1/1|100.0%|2.445|10.619|1,061.926|17.017|0|0|0|4.418|4.763|31.367|
|SobolJoint|Sampling and search|11.40|1,161.158|1/1|100.0%|4.348|11.411|1,141.118|15.899|0|0|0|1.261|0.043|2.837|
|STC|Numerical optimization|14.23|1,190.680|1/1|100.0%|2.569|10.226|1,022.602|21.230|0|0|0|17.110|22.239|107.500|
|AnytimePSRO|Numerical optimization|14.86|1,197.166|1/1|100.0%|2.859|10.195|1,019.492|19.844|0|0|0|5.918|28.905|123.006|
|LianEHA|Sampling and search|15.48|1,203.628|1/1|100.0%|16.762|10.182|1,018.232|21.138|0|0|0|17.033|7.689|139.537|
|H_OBCA|Numerical optimization|15.93|1,208.417|1/1|100.0%|2.699|11.919|1,191.873|14.556|0|0|0|0.643|0.047|1.299|
|RegionInit|Numerical optimization|20.31|1,254.007|1/1|100.0%|7.930|10.027|1,002.739|21.180|0|0|0|117.241|15.943|96.904|
|TriangleArea|Numerical optimization|23.76|1,290.013|1/1|100.0%|5.469|10.022|1,002.162|21.205|0|0|0|3.879|36.452|226.315|
|TPCKC|Numerical optimization|23.87|1,291.153|1/1|100.0%|64.174|10.060|1,006.017|20.539|0|0|0|35.401|0.602|228.592|
|ReducedSeed|Numerical optimization|24.30|1,295.634|1/1|100.0%|1.278|10.024|1,002.354|21.196|0|0|0|5.429|35.212|231.444|
|PointGap|Numerical optimization|26.97|1,323.439|1/1|100.0%|2.917|13.098|1,309.844|11.918|0|0|0|0.364|0.061|1.252|
|TopoAVP|Sampling and search|28.93|1,343.920|1/1|100.0%|13.429|13.298|1,329.810|12.501|0|0|0|0.308|0.030|1.270|
|SuGlobal|Numerical optimization|29.20|1,346.693|1/1|100.0%|2.726|12.534|1,253.412|14.118|0|0|0|7.191|3.117|68.854|
|CubicSDO|Numerical optimization|29.96|1,354.599|1/1|100.0%|2.530|12.842|1,284.162|16.447|0|0|0|6.531|5.080|42.379|
|FanMSDF|Numerical optimization|32.31|1,379.133|1/1|100.0%|4.839|13.472|1,347.159|16.585|0|0|0|0.360|0.366|14.663|
|SigPark|Numerical optimization|39.03|1,449.142|1/1|100.0%|2.092|13.311|1,331.083|15.858|0|0|0|8.243|5.871|88.086|
|RTR_TTS|Geometric|39.43|1,453.334|30/30|100.0%|0.034|14.215|1,421.498|17.330|0|0|0|3.566|0.044|10.896|
|GHATarget|Sampling and search|41.86|1,478.622|1/1|100.0%|1.373|13.680|1,368.016|12.004|0|0|0|11.217|4.268|83.116|
|DFTPAV_Path|Numerical optimization|43.77|1,498.501|1/1|100.0%|2.466|14.750|1,474.970|18.259|0|0|0|0.157|0.074|5.042|
|Eta3|Numerical optimization|46.97|1,531.889|1/1|100.0%|33.899|15.092|1,509.163|18.710|0|0|0|1.099|0.194|2.722|
|BOMP|Numerical optimization|47.69|1,539.427|1/1|100.0%|11.041|15.105|1,510.465|12.280|0|0|0|0.245|0.021|16.416|
|HullLocal|Numerical optimization|56.61|1,632.347|1/1|100.0%|4.178|16.214|1,621.423|9.249|0|0|0|0.380|0.031|1.264|
|GuoStrategy|Sampling and search|62.99|1,698.896|1/1|100.0%|0.100|16.710|1,670.996|18.833|0|0|0|7.974|4.80e-04|1.092|
|JuniorCG|Sampling and search|71.22|1,784.714|1/1|100.0%|0.316|17.589|1,758.885|20.004|0|0|0|0.206|0.193|5.426|
|HuaTunnel|Numerical optimization|75.48|1,829.038|1/1|100.0%|8.086|16.800|1,680.000|12.396|0|0|0|19.745|23.987|92.911|
|CaoNeighbor|Numerical optimization|79.76|1,873.656|1/1|100.0%|1.608|17.459|1,745.903|12.081|0|0|0|13.165|6.495|96.011|
|BetaPark|Geometric|86.76|1,946.634|1/1|100.0%|0.152|19.174|1,917.394|21.544|0|0|0|2.270|0.579|4.847|
|TEB|Sampling and search|91.19|1,992.798|30/30|100.0%|24.146|19.639|1,963.917|21.410|0|0|0|0.593|0.210|6.667|
|FuzzyGoal|Numerical optimization|92.46|2,006.014|1/1|100.0%|16.339|19.262|1,926.206|9.730|0|0|0|9.209|5.043|55.826|
|HA&#42;+CG|Sampling and search|93.02|2,011.872|1/1|100.0%|0.278|19.753|1,975.256|21.412|0|0|0|0.141|0.026|15.038|
|WadaPPR|Geometric|93.55|2,017.407|1/1|100.0%|0.089|19.874|1,987.415|22.508|0|0|0|6.148|7.64e-05|1.336|
|DPGrid|Sampling and search|99.76|2,082.184|1/1|100.0%|4.696|19.329|1,932.875|19.473|0|0|0|4.105|2.940|122.791|
|LIOM|Numerical optimization|104.25|2,128.915|1/1|100.0%|5.544|19.884|1,988.381|20.532|0|0|0|39.864|15.030|65.108|
|IPDDP|Numerical optimization|107.29|2,160.599|1/1|100.0%|7.013|20.372|2,037.200|10.467|0|0|0|23.571|10.497|78.865|
|SCPSM|Sampling and search|133.09|2,429.553|1/1|100.0%|0.158|19.703|1,970.331|32.658|0|0|0|9.371|0.001|417.192|
|BackCC|Sampling and search|142.05|2,522.966|1/1|100.0%|0.116|24.856|2,485.602|32.204|0|0|0|2.805|0.112|2.242|
|SLiFS|Numerical optimization|163.74|2,748.986|1/1|100.0%|9.982|26.640|2,663.955|8.684|0|0|0|14.598|5.487|56.262|
|KinoDeform|Numerical optimization|165.64|2,768.835|30/30|100.0%|2.199|27.350|2,735.045|32.815|0|0|0|0.540|0.112|0.323|
|GearQP|Sampling and search|166.15|2,774.155|1/1|100.0%|0.665|25.723|2,572.259|14.107|0|0|0|25.724|27.567|134.498|
|BiRRT_HC|Geometric|206.38|3,193.523|30/30|100.0%|0.021|31.286|3,128.615|53.283|0|0|0|1.063|0.325|10.237|
|DL_IAPS_PJSO|Numerical optimization|218.42|3,318.981|1/1|100.0%|6.241|33.034|3,303.426|13.598|0|0|0|0.205|0.946|0.807|
|DirectMap|Sampling and search|220.70|3,342.768|1/1|100.0%|3.821|12.319|1,231.898|20.697|0|0|0|362.233|122.834|1,605.106|
|CC_PRM|Geometric|257.67|3,728.108|30/30|100.0%|0.143|36.790|3,678.970|42.002|0|0|0|1.723|0.334|5.079|
|ArtRef|Numerical optimization|297.47|4,142.896|1/1|100.0%|7.199|35.537|3,553.675|16.346|0|0|0|550.759|1.526|20.590|
|RITP|Numerical optimization|297.95|4,147.946|1/1|100.0%|0.180|41.278|4,127.830|18.098|0|0|0|1.625|0.148|0.245|
|BiRRT_HCR|Geometric|313.84|4,313.597|30/30|100.0%|0.098|42.503|4,250.320|51.198|0|0|0|2.775|0.216|9.089|
|StateRoadmap|Sampling and search|314.14|4,316.734|1/1|100.0%|3.867|12.550|1,255.038|21.183|0|0|0|481.762|941.147|1,617.603|
|Sinusoid_RTR|Geometric|372.00|4,919.783|30/30|100.0%|0.861|48.328|4,832.810|67.544|0|0|0|2.008|0.014|17.406|
|SlotLoop|Knowledge-based|372.54|4,925.402|1/1|100.0%|0.136|12.681|1,268.120|21.234|0|0|0|333.811|167.489|3,134.749|
|CPRM|Sampling and search|376.67|4,968.409|30/30|100.0%|9.909|44.700|4,469.999|49.257|0|2|0|27.547|59.929|361.677|
|GuidanceRules|Knowledge-based|442.83|5,658.104|1/1|100.0%|0.011|12.415|1,241.496|18.668|0|0|0|562.283|1,691.380|2,144.278|
|AntiY|Sampling and search|580.65|7,094.581|1/1|100.0%|0.030|12.517|1,251.660|20.289|0|0|0|820.278|14.919|4,987.435|
|FeedbackParking|Simulation-based|725.62|8,605.601|1/1|100.0%|6.000|84.686|8,468.596|123.136|0|0|0|0.543|0.093|13.233|
|IMPlanner|Sampling and search|825.88|9,650.648|1/1|100.0%|0.082|12.858|1,285.803|21.043|0|0|0|1,262.029|924.994|6,156.779|
|LamirauxSmooth|Geometric|1,069.20|12,186.887|30/30|100.0%|1.843|119.299|11,929.931|240.299|0|0|0|2.949|2.431|11.277|
|PrAC|Sampling and search|1,204.12|13,593.183|1/1|100.0%|0.014|13.537|1,353.652|19.840|0|0|0|990.732|1,545.631|9,683.328|
|BL_Dijkstra|Sampling and search|1,447.71|16,132.146|1/1|100.0%|8.753|20.820|2,082.035|28.547|0|0|0|159.628|28.813|13,833.123|
|BicchiTangents|Sampling and search|1,485.32|16,524.248|1/1|100.0%|0.167|13.549|1,354.944|19.258|0|0|0|844.245|2,980.373|11,325.429|
|HJBA|Sampling and search|1,579.75|17,508.485|30/30|100.0%|49.770|15.033|1,503.294|21.842|0|10|0|590.350|1,557.220|13,835.778|
|RRTStarConnect|Sampling and search|2,057.30|22,486.127|30/30|100.0%|0.029|21.077|2,107.679|34.153|0|3|0|505.228|726.829|19,112.239|
|HOPE|Learning-based|2,094.48|22,873.595|29/30|96.7%|4.390|30.939|3,093.865|57.922|0|13|0|1,237.915|2,186.575|16,297.319|
|SmoothBiRRT|Sampling and search|3,256.00|34,980.505|29/30|96.7%|21.305|30.845|3,084.483|51.512|0|9|0|439.769|763.524|30,641.218|
|WGRRT|Sampling and search|4,813.39|51,213.555|30/30|100.0%|2.085|47.023|4,702.322|84.320|0|24|0|964.565|2,610.106|42,852.242|
|LaumondRS|Geometric|8,156.60|86,060.715|30/30|100.0%|0.168|14.300|1,430.000|19.755|0|0|0|961.933|2,944.091|80,704.936|
|NeuralFieldParking|Simulation-based|9,141.39|96,325.363|1/1|100.0%|6.170|22.630|2,263.026|34.149|0|0|0|890.677|3,200.624|89,936.888|
|BIAGT|Sampling and search|—|—|1/1|100.0%|0.083|—|—|—|0|1|0|—|—|—|
|TDR_OBCA|Numerical optimization|—|—|1/1|100.0%|3.364|—|—|—|0|1|0|—|—|—|
|OSEHS|Sampling and search|—|—|1/1|100.0%|5.110|—|—|—|0|1|0|—|—|—|
|PointPotentialOCP|Numerical optimization|—|—|1/1|100.0%|21.817|—|—|—|0|1|0|—|—|—|
|GraphBellman|Sampling and search|—|—|0/1|0.0%|40.567|—|—|—|0|—|—|—|—|—|

[Case data](cases/Case04.mat) · [Plot data](figures/data/HA_CG_04_01.npz) · [Cost key](#cost-of-a-contact-free-execution) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-05)

### Case 05

**Irregular · four-car pocket.** Four parked vehicles form an irregular pocket. The planner must find a way into the opening while reserving room to align the body.

![Case 05. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-05.png)

**Case reference cost 952.759** · HyperplaneOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Stalled|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|HyperplaneOCP|Numerical optimization|**0**|952.759|1/1|100.0%|4.037|9.116|911.631|18.194|0|0|0|0.074|0.053|22.806|
|IndirectOCP|Numerical optimization|1.18|964.008|1/1|100.0%|10.607|9.442|944.182|18.033|0|0|0|0.449|0.075|1.270|
|SE2_NMPC|Numerical optimization|5.61|1,006.208|1/1|100.0%|25.027|9.090|909.033|18.793|0|0|0|7.839|2.241|68.302|
|PointPotentialOCP|Numerical optimization|5.93|1,009.272|1/1|100.0%|5.088|9.090|908.959|18.790|0|0|0|9.316|0.342|71.865|
|VPF|Numerical optimization|10.60|1,053.772|1/1|100.0%|5.322|10.160|1,015.979|17.199|0|0|0|0.518|0.202|19.874|
|AnytimePSRO|Numerical optimization|16.03|1,105.451|1/1|100.0%|8.958|10.107|1,010.686|15.760|0|0|0|9.636|8.300|61.070|
|H_OBCA|Numerical optimization|16.22|1,107.267|1/1|100.0%|4.242|10.907|1,090.720|13.748|0|0|0|0.874|0.128|1.798|
|TriangleArea|Numerical optimization|19.22|1,135.874|1/1|100.0%|3.798|9.894|989.362|19.955|0|0|0|3.982|22.967|99.608|
|Eta3|Numerical optimization|19.59|1,139.430|1/1|100.0%|12.545|11.157|1,115.748|17.231|0|0|0|0.856|0.007|5.588|
|RegionInit|Numerical optimization|22.34|1,165.588|1/1|100.0%|32.839|9.899|989.912|19.944|0|0|0|16.102|27.953|111.677|
|PointGap|Numerical optimization|24.89|1,189.904|1/1|100.0%|3.524|11.760|1,175.980|12.196|0|0|0|0.431|0.068|1.230|
|ReducedSeed|Numerical optimization|29.44|1,233.287|1/1|100.0%|1.763|9.908|990.845|20.037|0|0|0|20.059|47.466|154.881|
|TopoAVP|Sampling and search|29.75|1,236.225|1/1|100.0%|17.414|12.223|1,222.261|12.392|0|0|0|0.354|0.025|1.192|
|SobolJoint|Sampling and search|34.60|1,282.429|1/1|100.0%|3.997|12.642|1,264.224|13.088|0|0|0|0.246|0.021|4.850|
|CubicSDO|Numerical optimization|36.41|1,299.665|1/1|100.0%|5.631|12.568|1,256.753|17.171|0|0|0|0.258|1.259|24.224|
|SuGlobal|Numerical optimization|36.98|1,305.128|1/1|100.0%|2.805|12.151|1,215.075|14.190|0|0|0|7.290|3.988|64.586|
|GHATarget|Sampling and search|42.69|1,359.491|1/1|100.0%|1.686|12.630|1,263.033|11.467|0|0|0|9.559|4.933|70.499|
|SigPark|Numerical optimization|45.94|1,390.502|1/1|100.0%|2.770|12.794|1,279.436|16.026|0|0|0|8.941|5.560|80.538|
|STC|Numerical optimization|48.48|1,414.610|1/1|100.0%|2.989|12.524|1,252.429|23.710|0|0|0|23.505|28.612|86.354|
|HullLocal|Numerical optimization|51.77|1,445.960|1/1|100.0%|3.404|14.334|1,433.408|10.706|0|0|0|0.506|0.058|1.282|
|BOMP|Numerical optimization|53.53|1,462.797|1/1|100.0%|8.398|14.284|1,428.395|11.621|0|0|0|0.303|0.028|22.450|
|FanMSDF|Numerical optimization|69.33|1,613.324|1/1|100.0%|13.441|15.900|1,589.997|14.112|0|0|0|0.784|0.410|8.020|
|GearQP|Sampling and search|76.89|1,685.319|1/1|100.0%|1.034|15.697|1,569.711|11.378|0|0|0|11.528|7.915|84.788|
|TDR_OBCA|Numerical optimization|80.63|1,720.950|1/1|100.0%|4.047|15.635|1,563.476|19.393|0|0|0|11.700|9.084|117.299|
|GuoStrategy|Sampling and search|84.01|1,753.196|1/1|100.0%|0.098|17.311|1,731.094|18.296|0|0|0|2.459|0.048|1.299|
|JuniorCG|Sampling and search|85.81|1,770.291|1/1|100.0%|1.176|17.354|1,735.370|20.533|0|0|0|1.516|0.257|12.616|
|LianEHA|Sampling and search|87.81|1,789.383|1/1|100.0%|14.095|16.632|1,663.222|21.155|0|0|0|20.001|5.059|79.946|
|WadaPPR|Geometric|104.12|1,944.812|1/1|100.0%|0.134|18.870|1,887.009|20.760|0|0|0|2.232|0.092|34.720|
|CaoNeighbor|Numerical optimization|104.36|1,947.030|1/1|100.0%|1.914|18.425|1,842.498|11.072|0|0|0|12.024|6.940|74.497|
|BackCC|Sampling and search|105.57|1,958.538|1/1|100.0%|0.680|19.377|1,937.717|17.738|0|0|0|1.648|0.104|1.331|
|SlotLoop|Knowledge-based|122.70|2,121.769|1/1|100.0%|0.197|11.672|1,167.198|19.527|0|0|0|12.816|1.531|920.697|
|BicchiTangents|Sampling and search|128.55|2,177.554|1/1|100.0%|0.171|12.939|1,293.949|18.878|0|0|0|27.534|163.553|673.641|
|BetaPark|Geometric|129.75|2,188.980|1/1|100.0%|0.569|21.516|2,151.630|20.903|0|0|0|3.234|0.723|12.491|
|IPDDP|Numerical optimization|132.22|2,212.449|1/1|100.0%|2.143|20.816|2,081.592|19.534|0|0|0|15.061|9.705|86.557|
|FuzzyGoal|Numerical optimization|134.59|2,235.051|1/1|100.0%|23.259|21.283|2,128.255|10.592|0|0|0|14.044|7.108|75.052|
|HuaTunnel|Numerical optimization|135.27|2,241.550|1/1|100.0%|9.295|20.968|2,096.760|18.141|0|0|0|15.705|8.404|102.539|
|TEB|Sampling and search|139.38|2,280.708|30/30|100.0%|26.360|22.534|2,253.396|21.002|0|0|0|0.811|0.316|5.183|
|HA&#42;+CG|Sampling and search|146.07|2,344.406|1/1|100.0%|0.820|23.056|2,305.598|22.288|0|0|0|0.346|0.178|15.995|
|RITP|Numerical optimization|151.43|2,395.485|1/1|100.0%|0.572|23.832|2,383.175|11.689|0|0|0|0.229|2.65e-04|0.392|
|StateRoadmap|Sampling and search|164.00|2,515.306|1/1|100.0%|1.695|12.763|1,276.318|19.657|0|0|0|25.910|47.464|1,145.957|
|AntiY|Sampling and search|168.68|2,559.890|1/1|100.0%|0.115|12.226|1,222.560|19.638|0|0|0|13.025|0.215|1,304.452|
|DPGrid|Sampling and search|185.64|2,721.484|1/1|100.0%|86.435|26.243|2,624.286|24.314|0|0|0|2.788|1.162|68.934|
|BiRRT_HC|Geometric|190.41|2,766.887|30/30|100.0%|0.020|27.130|2,712.992|42.889|0|0|0|0.395|0.061|10.551|
|KinoDeform|Numerical optimization|192.07|2,782.710|29/30|96.7%|4.049|27.387|2,738.679|42.692|0|0|0|0.827|0.113|0.399|
|SLiFS|Numerical optimization|196.83|2,828.042|1/1|100.0%|5.419|26.605|2,660.470|15.704|0|0|0|19.531|10.306|122.033|
|DL_IAPS_PJSO|Numerical optimization|198.51|2,844.099|1/1|100.0%|3.485|28.286|2,828.574|12.602|0|0|0|0.515|1.170|1.239|
|DirectMap|Sampling and search|213.53|2,987.223|1/1|100.0%|1.350|15.165|1,516.459|26.759|0|0|0|588.443|102.961|752.601|
|LIOM|Numerical optimization|230.52|3,149.059|1/1|100.0%|16.661|29.432|2,943.158|28.972|0|0|0|23.518|14.432|138.980|
|BIAGT|Sampling and search|253.61|3,369.068|1/1|100.0%|0.026|20.935|2,093.520|33.780|0|0|0|69.877|179.334|992.557|
|PrAC|Sampling and search|279.42|3,614.979|1/1|100.0%|0.081|12.688|1,268.836|20.241|0|0|0|31.331|0.955|2,293.616|
|OSEHS|Sampling and search|283.92|3,657.819|1/1|100.0%|0.099|12.767|1,276.689|19.698|0|0|0|59.960|166.119|2,135.354|
|ArtRef|Numerical optimization|289.00|3,706.255|1/1|100.0%|6.994|36.726|3,672.618|14.607|0|0|0|0.643|0.262|18.125|
|IMPlanner|Sampling and search|298.25|3,794.378|1/1|100.0%|0.162|17.387|1,738.725|27.867|0|0|0|269.357|156.341|1,602.088|
|BiRRT_HCR|Geometric|304.32|3,852.216|30/30|100.0%|0.076|37.915|3,791.524|48.344|0|0|0|3.002|0.068|9.278|
|LaumondRS|Geometric|305.08|3,859.402|30/30|100.0%|0.620|13.535|1,353.496|19.993|0|0|0|56.289|190.579|2,239.045|
|CC_PRM|Geometric|317.37|3,976.526|30/30|100.0%|0.326|39.189|3,918.938|50.041|0|0|0|1.554|0.220|5.773|
|CPRM|Sampling and search|341.45|4,205.945|27/30|90.0%|16.392|39.619|3,961.910|37.307|0|0|0|11.972|9.085|185.672|
|HOPE|Learning-based|460.66|5,341.705|30/30|100.0%|0.784|16.439|1,643.938|28.160|0|2|0|66.777|203.435|3,399.395|
|NeuralFieldParking|Simulation-based|529.44|5,997.026|1/1|100.0%|6.480|12.987|1,298.690|19.898|0|0|0|229.973|160.768|4,287.697|
|HJBA|Sampling and search|535.32|6,053.057|30/30|100.0%|49.114|18.129|1,812.896|29.952|0|4|0|90.691|358.369|3,761.149|
|SCPSM|Sampling and search|657.76|7,219.660|1/1|100.0%|0.327|27.372|2,737.174|48.204|0|0|0|9.323|1.839|4,423.120|
|RRTStarConnect|Sampling and search|705.98|7,679.033|30/30|100.0%|0.035|16.687|1,668.720|27.500|0|4|0|71.682|218.128|5,693.003|
|BL_Dijkstra|Sampling and search|878.27|9,320.535|1/1|100.0%|17.717|13.074|1,307.370|19.681|0|0|0|708.088|189.521|7,095.875|
|LamirauxSmooth|Geometric|961.13|10,109.965|30/30|100.0%|1.665|98.998|9,899.828|194.205|0|0|0|0.661|0.054|15.216|
|Sinusoid_RTR|Geometric|1,257.06|12,929.469|8/30|26.7%|5.120|123.897|12,389.716|337.267|0|0|0|1.747|2.209|198.530|
|WGRRT|Sampling and search|1,520.26|15,437.181|30/30|100.0%|2.660|42.580|4,258.021|75.513|0|18|0|551.257|802.449|9,749.941|
|SmoothBiRRT|Sampling and search|1,694.48|17,097.060|17/30|56.7%|56.871|20.724|2,072.447|33.278|0|2|0|65.345|184.959|14,741.030|
|RTR_TTS|Geometric|2,284.30|22,716.588|27/30|90.0%|2.102|224.674|22,467.384|211.149|0|0|0|1.240|0.062|36.752|
|TPCKC|Numerical optimization|—|—|1/1|100.0%|8.002|—|—|—|0|1|0|—|—|—|
|GuidanceRules|Knowledge-based|—|—|0/1|0.0%|0.037|—|—|—|1|—|—|—|—|—|
|FeedbackParking|Simulation-based|—|—|0/1|0.0%|3.730|—|—|—|0|—|—|—|—|—|
|DFTPAV_Path|Numerical optimization|—|—|0/1|0.0%|4.658|—|—|—|0|—|—|—|—|—|
|GraphBellman|Sampling and search|—|—|0/1|0.0%|33.461|—|—|—|0|—|—|—|—|—|

[Case data](cases/Case05.mat) · [Plot data](figures/data/HA_CG_05_01.npz) · [Cost key](#cost-of-a-contact-free-execution) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-06)

### Case 06

**Twin pillars · staggered bay entrance.** Two staggered pillars constrain the entrance between parked cars. The vehicle must clear both pillars before it settles against the back wall.

![Case 06. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-06.png)

**Case reference cost 1,063.711** · SE2_NMPC, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Stalled|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|SE2_NMPC|Numerical optimization|**0**|1,063.711|1/1|100.0%|20.825|10.293|1,029.280|20.550|0|0|0|2.557|3.449|7.876|
|HyperplaneOCP|Numerical optimization|0.86|1,072.901|1/1|100.0%|46.110|10.333|1,033.333|18.656|0|0|0|0.575|0.021|20.315|
|TPCKC|Numerical optimization|10.94|1,180.064|1/1|100.0%|57.284|10.352|1,035.225|18.742|0|0|0|15.598|3.572|106.927|
|H_OBCA|Numerical optimization|15.42|1,227.758|1/1|100.0%|19.157|12.109|1,210.876|14.039|0|0|0|1.215|0.059|1.569|
|AnytimePSRO|Numerical optimization|20.40|1,280.705|1/1|100.0%|20.844|11.924|1,192.387|16.266|0|0|0|8.517|1.061|62.474|
|ReducedSeed|Numerical optimization|23.47|1,313.340|1/1|100.0%|8.570|11.827|1,182.749|32.266|0|0|0|5.670|0.776|91.880|
|TriangleArea|Numerical optimization|23.56|1,314.307|1/1|100.0%|25.914|11.860|1,186.012|32.047|0|0|0|4.177|0.904|91.166|
|PointGap|Numerical optimization|26.20|1,342.402|1/1|100.0%|10.673|13.285|1,328.465|11.852|0|0|0|0.432|0.038|1.616|
|Eta3|Numerical optimization|29.52|1,377.727|1/1|100.0%|25.328|13.363|1,336.267|24.016|0|0|0|11.079|0.272|6.093|
|RegionInit|Numerical optimization|31.27|1,396.380|1/1|100.0%|26.426|11.420|1,141.965|21.176|0|0|0|7.618|2.600|223.021|
|SuGlobal|Numerical optimization|43.16|1,522.807|1/1|100.0%|10.091|14.375|1,437.524|19.126|0|0|0|5.329|2.172|58.656|
|SobolJoint|Sampling and search|48.93|1,584.229|1/1|100.0%|7.317|15.698|1,569.837|11.126|0|0|0|0.038|0.013|3.214|
|CubicSDO|Numerical optimization|51.17|1,608.027|1/1|100.0%|10.610|14.968|1,496.772|25.510|0|0|0|0.613|2.967|82.164|
|HullLocal|Numerical optimization|52.77|1,625.004|1/1|100.0%|18.557|16.125|1,612.535|10.310|0|0|0|0.474|0.030|1.654|
|SigPark|Numerical optimization|56.88|1,668.754|1/1|100.0%|11.435|15.055|1,505.477|24.363|0|0|0|1.656|2.926|134.332|
|RTR_TTS|Geometric|66.29|1,768.820|30/30|100.0%|0.026|17.250|1,724.979|23.955|0|0|0|6.720|2.67e-08|13.167|
|FanMSDF|Numerical optimization|72.30|1,832.742|1/1|100.0%|11.112|17.869|1,786.864|22.580|0|0|0|0.285|0.055|22.959|
|GuoStrategy|Sampling and search|76.13|1,873.513|1/1|100.0%|0.101|18.483|1,848.285|20.217|0|0|0|0.229|0.006|4.777|
|HuaTunnel|Numerical optimization|85.09|1,968.791|1/1|100.0%|17.004|18.277|1,827.680|20.438|0|0|0|8.861|0.223|111.589|
|BicchiTangents|Sampling and search|88.54|2,005.567|1/1|100.0%|0.194|13.902|1,390.171|21.155|0|0|0|32.189|79.889|482.163|
|JuniorCG|Sampling and search|91.08|2,032.569|1/1|100.0%|6.823|19.981|1,998.137|27.258|0|0|0|2.205|0.306|4.663|
|WadaPPR|Geometric|99.13|2,118.145|1/1|100.0%|0.504|20.706|2,070.572|23.539|0|0|0|0.414|2.05e-04|23.619|
|GearQP|Sampling and search|104.00|2,170.022|1/1|100.0%|7.099|20.272|2,027.162|18.240|0|0|0|7.453|3.398|113.769|
|FuzzyGoal|Numerical optimization|106.37|2,195.210|1/1|100.0%|46.245|21.000|2,100.000|10.981|0|0|0|4.990|3.641|75.598|
|SlotLoop|Knowledge-based|113.47|2,270.657|1/1|100.0%|0.565|14.567|1,456.732|27.280|0|0|0|18.418|18.690|749.537|
|TDR_OBCA|Numerical optimization|114.68|2,283.557|1/1|100.0%|28.397|20.830|2,083.034|19.259|0|0|0|15.438|3.692|162.133|
|CaoNeighbor|Numerical optimization|120.62|2,346.736|1/1|100.0%|8.256|22.389|2,238.920|15.899|0|0|0|7.633|1.323|82.960|
|DFTPAV_Path|Numerical optimization|133.21|2,480.667|1/1|100.0%|20.871|24.380|2,438.040|26.304|0|0|0|0.854|1.522|13.947|
|DPGrid|Sampling and search|137.02|2,521.175|1/1|100.0%|10.812|22.579|2,257.930|25.436|0|0|0|0.256|0.035|237.518|
|VPF|Numerical optimization|146.40|2,620.995|1/1|100.0%|27.063|25.359|2,535.853|33.019|0|0|0|0.956|1.216|49.951|
|IPDDP|Numerical optimization|152.33|2,684.079|1/1|100.0%|10.002|25.576|2,557.579|19.442|0|0|0|13.067|0.174|93.818|
|GHATarget|Sampling and search|153.02|2,691.399|1/1|100.0%|1.892|25.620|2,561.999|11.533|0|0|0|5.560|1.431|110.875|
|TopoAVP|Sampling and search|162.79|2,795.320|1/1|100.0%|20.401|27.215|2,721.461|41.652|0|0|0|2.492|0.309|29.407|
|SLiFS|Numerical optimization|169.29|2,864.428|1/1|100.0%|17.843|26.620|2,661.983|17.030|0|0|0|14.150|3.774|167.492|
|BetaPark|Geometric|171.03|2,882.989|1/1|100.0%|6.628|28.441|2,844.095|28.865|0|0|0|4.275|0.678|5.077|
|LianEHA|Sampling and search|173.31|2,907.217|1/1|100.0%|12.335|26.784|2,678.395|23.652|0|0|0|14.456|1.400|189.314|
|TEB|Sampling and search|176.39|2,940.019|30/30|100.0%|35.668|29.001|2,900.106|28.777|0|0|0|3.398|0.497|7.241|
|HA&#42;+CG|Sampling and search|183.19|3,012.325|1/1|100.0%|6.796|29.726|2,972.625|30.392|0|0|0|1.673|0.179|7.457|
|LIOM|Numerical optimization|192.33|3,109.569|1/1|100.0%|16.733|29.335|2,933.459|29.027|0|0|0|40.959|6.143|99.982|
|BackCC|Sampling and search|194.02|3,127.471|1/1|100.0%|6.638|30.908|3,090.757|32.976|0|0|0|1.084|0.093|2.562|
|RITP|Numerical optimization|196.99|3,159.160|1/1|100.0%|6.658|31.394|3,139.448|18.285|0|0|0|0.260|0.197|0.970|
|StateRoadmap|Sampling and search|211.01|3,308.199|1/1|100.0%|3.618|14.435|1,443.483|21.090|0|0|0|126.901|57.382|1,659.343|
|KinoDeform|Numerical optimization|238.93|3,605.233|30/30|100.0%|3.854|35.557|3,555.739|48.281|0|0|0|0.688|0.096|0.430|
|BiRRT_HC|Geometric|242.92|3,647.627|29/30|96.7%|0.028|35.670|3,566.970|61.359|1|0|0|1.834|0.463|17.000|
|CC_PRM|Geometric|246.97|3,690.784|30/30|100.0%|0.137|36.348|3,634.778|46.118|0|0|0|1.964|0.237|7.687|
|NeuralFieldParking|Simulation-based|254.41|3,769.869|1/1|100.0%|6.415|23.428|2,342.815|36.401|0|0|0|1.263|8.717|1,380.673|
|HOPE|Learning-based|281.10|4,053.782|30/30|100.0%|1.114|22.858|2,285.804|37.370|0|2|0|61.707|49.166|1,619.735|
|BiRRT_HCR|Geometric|301.42|4,269.942|30/30|100.0%|0.079|41.980|4,197.966|57.542|0|0|0|2.044|0.087|12.303|
|DL_IAPS_PJSO|Numerical optimization|302.84|4,285.070|1/1|100.0%|8.046|42.649|4,264.928|17.441|0|0|0|0.259|0.488|1.954|
|ArtRef|Numerical optimization|324.53|4,515.771|1/1|100.0%|13.273|44.634|4,463.397|19.536|0|0|0|0.868|3.158|28.811|
|GraphBellman|Sampling and search|360.76|4,901.138|1/1|100.0%|22.179|15.014|1,501.446|22.463|0|0|0|577.590|77.834|2,721.805|
|CPRM|Sampling and search|398.06|5,297.881|30/30|100.0%|10.789|50.598|5,059.804|51.323|0|0|0|2.252|3.988|180.514|
|HJBA|Sampling and search|434.78|5,688.471|30/30|100.0%|51.687|20.361|2,036.060|33.735|0|6|0|94.881|191.502|3,332.292|
|SCPSM|Sampling and search|471.52|6,079.324|1/1|100.0%|0.418|29.678|2,967.795|49.232|0|0|0|10.261|2.011|3,050.025|
|DirectMap|Sampling and search|502.72|6,411.250|1/1|100.0%|2.478|14.231|1,423.082|21.122|0|0|0|790.504|110.336|4,066.207|
|PrAC|Sampling and search|537.87|6,785.071|1/1|100.0%|0.109|18.272|1,827.159|28.803|0|0|0|34.091|122.043|4,772.976|
|BL_Dijkstra|Sampling and search|583.15|7,266.751|1/1|100.0%|18.614|14.381|1,438.135|20.813|0|0|0|655.706|15.159|5,136.938|
|LaumondRS|Geometric|627.41|7,737.522|30/30|100.0%|6.727|18.606|1,860.552|29.569|0|0|0|16.880|31.868|5,798.651|
|Sinusoid_RTR|Geometric|762.28|9,172.119|13/30|43.3%|3.979|89.918|8,991.776|138.221|0|0|0|4.778|0.257|37.087|
|LamirauxSmooth|Geometric|921.96|10,870.731|30/30|100.0%|7.952|106.495|10,649.534|207.892|0|0|0|3.001|0.058|10.246|
|RRTStarConnect|Sampling and search|992.47|11,620.757|30/30|100.0%|0.043|23.781|2,378.126|38.116|0|4|0|245.947|221.569|8,736.999|
|SmoothBiRRT|Sampling and search|1,835.61|20,589.289|24/30|80.0%|42.883|22.268|2,226.850|35.862|0|4|0|151.023|274.583|17,900.971|
|AntiY|Sampling and search|1,841.24|20,649.145|1/1|100.0%|0.598|31.491|3,149.067|44.478|0|0|0|4.818|1.87e-05|17,450.782|
|WGRRT|Sampling and search|1,881.89|21,081.626|30/30|100.0%|2.584|45.542|4,554.167|78.123|0|21|0|211.844|613.219|15,624.273|
|IMPlanner|Sampling and search|1,986.94|22,199.048|1/1|100.0%|0.171|24.854|2,485.362|49.510|0|0|0|626.647|352.738|18,684.790|
|BIAGT|Sampling and search|—|—|1/1|100.0%|0.447|—|—|—|0|1|0|—|—|—|
|BOMP|Numerical optimization|—|—|1/1|100.0%|27.183|—|—|—|0|1|0|—|—|—|
|GuidanceRules|Knowledge-based|—|—|0/1|0.0%|0.002|—|—|—|0|—|—|—|—|—|
|FeedbackParking|Simulation-based|—|—|0/1|0.0%|7.971|—|—|—|0|—|—|—|—|—|
|STC|Numerical optimization|—|—|0/1|0.0%|8.536|—|—|—|0|—|—|—|—|—|
|PointPotentialOCP|Numerical optimization|—|—|0/1|0.0%|9.381|—|—|—|1|—|—|—|—|—|
|IndirectOCP|Numerical optimization|—|—|0/1|0.0%|36.187|—|—|—|0|—|—|—|—|—|
|OSEHS|Sampling and search|—|—|0/1|0.0%|97.021|—|—|—|0|—|—|—|—|—|

[Case data](cases/Case06.mat) · [Plot data](figures/data/HA_CG_06_01.npz) · [Cost key](#cost-of-a-contact-free-execution) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-07)

### Case 07

**End bay · wall and side row.** A wall and a row of vehicles border an end bay. This local layout retains five parked vehicles and one wall from TPCAP case 17.

![Case 07. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-07.png)

**Case reference cost 896.370** · IndirectOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Stalled|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|IndirectOCP|Numerical optimization|**0**|896.370|1/1|100.0%|8.018|8.779|877.879|16.593|0|0|0|0.356|0.011|1.531|
|PointPotentialOCP|Numerical optimization|5.06|941.734|1/1|100.0%|3.711|8.637|863.730|16.994|0|0|0|4.293|10.346|46.370|
|HyperplaneOCP|Numerical optimization|6.02|950.313|1/1|100.0%|12.717|8.665|866.490|16.448|0|0|0|2.911|1.497|62.966|
|SE2_NMPC|Numerical optimization|7.26|961.467|1/1|100.0%|20.917|8.637|863.714|16.994|0|0|0|5.228|11.739|63.793|
|ReducedSeed|Numerical optimization|7.90|967.170|1/1|100.0%|2.764|8.677|867.725|16.890|0|0|0|12.558|16.920|53.077|
|TriangleArea|Numerical optimization|7.90|967.177|1/1|100.0%|28.626|8.677|867.725|16.890|0|0|0|12.550|16.916|53.096|
|AnytimePSRO|Numerical optimization|12.74|1,010.593|1/1|100.0%|6.323|8.813|881.291|16.349|0|0|0|25.306|1.820|85.827|
|VPF|Numerical optimization|16.05|1,040.279|1/1|100.0%|34.619|9.389|938.938|14.348|0|0|0|2.383|8.567|76.043|
|H_OBCA|Numerical optimization|19.31|1,069.467|1/1|100.0%|4.034|10.547|1,054.661|12.212|0|0|0|0.588|0.033|1.973|
|RegionInit|Numerical optimization|23.50|1,107.037|1/1|100.0%|31.992|9.909|990.889|28.393|0|0|0|11.346|1.168|75.242|
|PointGap|Numerical optimization|26.27|1,131.864|1/1|100.0%|2.513|11.191|1,119.109|11.105|0|0|0|0.380|0.003|1.267|
|CubicSDO|Numerical optimization|30.27|1,167.672|1/1|100.0%|1.858|11.106|1,110.576|13.718|0|0|0|0.503|1.964|40.912|
|FanMSDF|Numerical optimization|30.65|1,171.076|1/1|100.0%|4.787|11.149|1,114.900|15.046|0|0|0|0.314|0.003|40.813|
|TopoAVP|Sampling and search|33.23|1,194.265|1/1|100.0%|24.701|11.816|1,181.570|11.021|0|0|0|0.329|0.018|1.327|
|SuGlobal|Numerical optimization|33.69|1,198.335|1/1|100.0%|5.213|11.258|1,125.762|12.821|0|0|0|2.160|0.256|57.337|
|Eta3|Numerical optimization|35.15|1,211.456|1/1|100.0%|11.558|11.797|1,179.689|16.048|0|0|0|0.358|0.076|15.285|
|BackCC|Sampling and search|36.32|1,221.928|1/1|100.0%|0.069|12.033|1,203.268|15.613|0|0|0|0.104|0.010|2.932|
|SigPark|Numerical optimization|37.59|1,233.299|1/1|100.0%|2.560|11.476|1,147.574|13.301|0|0|0|2.506|0.810|69.109|
|DFTPAV_Path|Numerical optimization|42.32|1,275.741|1/1|100.0%|12.112|12.384|1,238.362|15.728|0|0|0|0.833|0.034|20.784|
|TPCKC|Numerical optimization|45.48|1,304.062|1/1|100.0%|3.943|8.667|866.658|16.719|0|0|0|36.002|2.025|382.659|
|GHATarget|Sampling and search|48.52|1,331.291|1/1|100.0%|1.978|12.505|1,250.537|12.129|0|0|0|6.705|0.418|61.503|
|SobolJoint|Sampling and search|49.48|1,339.874|1/1|100.0%|4.907|13.245|1,324.479|12.336|0|0|0|0.209|0.035|2.815|
|BOMP|Numerical optimization|50.19|1,346.296|1/1|100.0%|8.364|13.272|1,327.153|11.586|0|0|0|0.265|0.037|7.255|
|JuniorCG|Sampling and search|50.22|1,346.507|1/1|100.0%|0.202|13.156|1,315.643|16.907|0|0|0|3.949|0.528|9.480|
|HullLocal|Numerical optimization|53.22|1,373.440|1/1|100.0%|3.378|13.618|1,361.819|9.867|0|0|0|0.429|0.001|1.324|
|BiRRT_HC|Geometric|55.20|1,391.178|30/30|100.0%|0.009|13.649|1,364.876|22.696|0|0|0|1.120|0.285|2.201|
|GuoStrategy|Sampling and search|60.20|1,435.970|1/1|100.0%|0.060|14.179|1,417.933|17.025|0|0|0|0.115|0.005|0.892|
|GearQP|Sampling and search|69.71|1,521.230|1/1|100.0%|0.459|14.535|1,453.499|10.919|0|0|0|3.908|1.026|51.878|
|TEB|Sampling and search|71.58|1,537.975|30/30|100.0%|33.792|15.070|1,507.003|17.414|0|0|0|3.175|0.505|9.878|
|TDR_OBCA|Numerical optimization|75.50|1,573.144|1/1|100.0%|36.406|13.688|1,368.751|24.075|0|0|0|12.189|0.703|167.425|
|BetaPark|Geometric|77.31|1,589.382|1/1|100.0%|0.068|15.536|1,553.589|17.892|0|0|0|4.411|0.757|12.733|
|HA&#42;+CG|Sampling and search|78.05|1,596.020|1/1|100.0%|0.246|15.282|1,528.216|17.981|0|0|0|3.130|0.429|46.264|
|CaoNeighbor|Numerical optimization|78.92|1,603.803|1/1|100.0%|2.056|15.429|1,542.939|10.245|0|0|0|4.470|1.042|45.107|
|WadaPPR|Geometric|88.09|1,685.998|1/1|100.0%|0.018|16.498|1,649.792|19.608|0|0|0|1.156|0.014|15.428|
|IPDDP|Numerical optimization|111.14|1,892.569|1/1|100.0%|1.298|17.802|1,780.227|9.509|0|0|0|37.601|8.962|56.270|
|HuaTunnel|Numerical optimization|112.16|1,901.725|1/1|100.0%|8.796|18.123|1,812.337|17.771|0|0|0|4.713|0.761|66.143|
|RITP|Numerical optimization|121.56|1,986.040|1/1|100.0%|0.226|19.737|1,973.721|11.466|0|0|0|0.232|0.191|0.429|
|FuzzyGoal|Numerical optimization|142.78|2,176.164|1/1|100.0%|36.438|20.779|2,077.860|10.518|0|0|0|2.538|0.255|84.993|
|STC|Numerical optimization|154.93|2,285.117|1/1|100.0%|3.127|21.134|2,113.365|28.465|0|0|0|24.376|18.401|100.510|
|IMPlanner|Sampling and search|162.95|2,357.028|1/1|100.0%|0.071|17.878|1,787.763|31.940|0|0|0|17.713|8.323|511.289|
|NeuralFieldParking|Simulation-based|168.03|2,402.577|1/1|100.0%|7.044|20.045|2,004.510|31.759|0|0|0|13.581|0.073|352.654|
|CPRM|Sampling and search|193.24|2,628.505|30/30|100.0%|12.394|18.151|1,815.119|20.416|0|0|0|4.319|11.920|776.731|
|CC_PRM|Geometric|194.65|2,641.133|30/30|100.0%|0.097|26.000|2,599.983|32.480|0|0|0|2.595|0.348|5.727|
|LaumondRS|Geometric|198.25|2,673.435|30/30|100.0%|0.127|12.221|1,222.131|17.755|0|0|0|54.845|0.807|1,377.897|
|DirectMap|Sampling and search|199.61|2,685.596|1/1|100.0%|2.952|21.032|2,103.179|34.306|0|0|0|349.799|147.437|50.876|
|RTR_TTS|Geometric|209.73|2,776.297|30/30|100.0%|0.018|27.306|2,730.640|26.476|0|0|0|6.084|3.23e-10|13.097|
|SLiFS|Numerical optimization|213.75|2,812.351|1/1|100.0%|37.630|26.837|2,683.683|17.610|0|0|0|15.307|1.093|94.657|
|DPGrid|Sampling and search|222.50|2,890.783|1/1|100.0%|5.887|26.204|2,620.355|31.403|0|0|0|2.929|2.208|233.888|
|SCPSM|Sampling and search|225.30|2,915.933|1/1|100.0%|0.099|28.565|2,856.464|46.237|0|0|0|8.193|3.05e-04|5.040|
|DL_IAPS_PJSO|Numerical optimization|244.70|3,089.757|1/1|100.0%|24.181|30.766|3,076.553|12.363|0|0|0|0.006|0.226|0.609|
|BicchiTangents|Sampling and search|245.89|3,100.456|1/1|100.0%|0.179|14.977|1,497.689|25.086|0|0|0|82.462|69.247|1,425.971|
|ArtRef|Numerical optimization|251.40|3,149.872|1/1|100.0%|6.723|31.244|3,124.360|13.994|0|0|0|0.356|3.057|8.105|
|KinoDeform|Numerical optimization|260.12|3,227.975|30/30|100.0%|2.886|31.796|3,179.554|47.074|0|0|0|0.667|0.126|0.554|
|SlotLoop|Knowledge-based|275.49|3,365.760|1/1|100.0%|0.080|16.700|1,669.954|25.996|0|0|0|46.761|15.228|1,607.822|
|PrAC|Sampling and search|283.01|3,433.156|1/1|100.0%|0.069|25.965|2,596.452|46.080|0|0|0|15.355|8.969|766.300|
|BIAGT|Sampling and search|296.45|3,553.697|1/1|100.0%|0.017|19.312|1,931.220|31.675|0|0|0|83.488|96.179|1,411.136|
|StateRoadmap|Sampling and search|334.33|3,893.239|1/1|100.0%|3.412|17.072|1,707.218|27.233|0|0|0|67.776|33.199|2,057.813|
|OSEHS|Sampling and search|367.89|4,194.055|1/1|100.0%|0.277|21.039|2,103.859|33.531|0|0|0|126.463|573.636|1,356.567|
|BiRRT_HCR|Geometric|376.36|4,269.964|30/30|100.0%|0.178|42.021|4,202.139|55.780|0|0|0|2.604|0.096|9.345|
|HJBA|Sampling and search|376.65|4,272.508|30/30|100.0%|49.618|20.392|2,039.154|32.643|0|2|0|116.375|166.892|1,917.445|
|HOPE|Learning-based|526.69|5,617.438|29/30|96.7%|4.426|21.177|2,117.742|42.582|0|2|0|160.767|317.483|2,978.865|
|RRTStarConnect|Sampling and search|530.90|5,655.211|30/30|100.0%|0.040|21.960|2,195.999|35.203|0|4|0|57.635|59.610|3,306.764|
|LianEHA|Sampling and search|596.22|6,240.690|1/1|100.0%|6.752|57.629|5,762.942|65.419|0|0|0|80.591|11.398|320.341|
|Sinusoid_RTR|Geometric|613.42|6,394.880|30/30|100.0%|1.047|62.634|6,263.435|92.142|0|0|0|17.022|2.62e-05|22.280|
|WGRRT|Sampling and search|712.82|7,285.891|30/30|100.0%|2.731|23.253|2,325.304|38.101|0|3|0|162.031|149.135|4,611.321|
|LIOM|Numerical optimization|872.66|8,718.617|1/1|100.0%|45.766|72.657|7,265.692|134.516|0|0|0|128.576|60.611|1,129.221|
|LamirauxSmooth|Geometric|984.14|9,717.880|30/30|100.0%|1.151|95.288|9,528.769|185.496|0|0|0|0.197|0.334|3.084|
|SmoothBiRRT|Sampling and search|3,403.24|31,401.998|27/30|90.0%|36.560|31.110|3,110.969|50.179|0|12|0|98.617|151.380|27,990.853|
|AntiY|Sampling and search|5,852.40|53,355.549|1/1|100.0%|0.089|17.223|1,722.330|25.928|0|0|0|154.344|135.340|51,317.608|
|BL_Dijkstra|Sampling and search|—|—|1/1|100.0%|25.113|—|—|—|0|1|0|—|—|—|
|GuidanceRules|Knowledge-based|—|—|0/1|0.0%|0.002|—|—|—|0|—|—|—|—|—|
|FeedbackParking|Simulation-based|—|—|0/1|0.0%|0.043|—|—|—|0|—|—|—|—|—|
|GraphBellman|Sampling and search|—|—|0/1|0.0%|26.399|—|—|—|0|—|—|—|—|—|

[Case data](cases/Case07.mat) · [Plot data](figures/data/HA_CG_07_01.npz) · [Cost key](#cost-of-a-contact-free-execution) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-08)

### Case 08

**Post enclosure · protected parking pocket.** Six separate posts surround the pocket. The gaps remain open, so the path of a vehicle corner matters as much as the rear-axle path.

![Case 08. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-08.png)

**Case reference cost 1,342.498** · IndirectOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Stalled|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|IndirectOCP|Numerical optimization|**0**|1,342.498|1/1|100.0%|12.649|13.043|1,304.254|33.336|0|0|0|1.321|0.085|3.502|
|SE2_NMPC|Numerical optimization|4.23|1,399.344|1/1|100.0%|41.974|12.366|1,236.619|33.219|0|0|0|4.837|11.918|112.751|
|HyperplaneOCP|Numerical optimization|15.53|1,550.998|1/1|100.0%|27.178|12.429|1,242.913|31.971|0|0|0|7.411|12.516|256.186|
|VPF|Numerical optimization|24.45|1,670.789|1/1|100.0%|7.196|15.906|1,590.623|29.574|0|0|0|2.802|8.405|39.385|
|LianEHA|Sampling and search|31.15|1,760.692|1/1|100.0%|14.362|14.521|1,452.052|35.489|0|0|0|43.563|71.662|157.926|
|ReducedSeed|Numerical optimization|31.44|1,764.542|1/1|100.0%|2.318|14.508|1,450.828|35.380|0|0|0|5.973|45.200|227.161|
|AnytimePSRO|Numerical optimization|31.74|1,768.636|1/1|100.0%|4.097|14.586|1,458.629|32.372|0|0|0|13.197|50.684|213.755|
|FanMSDF|Numerical optimization|36.93|1,838.248|1/1|100.0%|13.405|17.895|1,789.518|30.447|0|0|0|2.331|0.696|15.255|
|TriangleArea|Numerical optimization|37.08|1,840.357|1/1|100.0%|10.404|14.545|1,454.465|35.456|0|0|0|18.852|50.166|281.417|
|CubicSDO|Numerical optimization|39.98|1,879.218|1/1|100.0%|6.611|18.400|1,839.993|28.530|0|0|0|2.352|2.215|6.127|
|GHATarget|Sampling and search|42.32|1,910.681|1/1|100.0%|1.838|17.355|1,735.533|14.858|0|0|0|7.376|0.830|152.083|
|BOMP|Numerical optimization|44.62|1,941.543|1/1|100.0%|17.342|18.548|1,854.811|24.675|0|0|0|0.768|0.238|61.050|
|HullLocal|Numerical optimization|47.40|1,978.850|1/1|100.0%|54.827|19.579|1,957.866|17.298|0|0|0|0.654|0.087|2.945|
|SuGlobal|Numerical optimization|54.88|2,079.264|1/1|100.0%|5.417|18.814|1,881.354|27.371|0|0|0|3.546|0.939|166.053|
|SigPark|Numerical optimization|56.53|2,101.394|1/1|100.0%|8.908|19.106|1,910.628|27.963|0|0|0|7.238|4.290|151.275|
|JuniorCG|Sampling and search|61.06|2,162.191|1/1|100.0%|0.561|21.158|2,115.824|33.958|0|0|0|1.574|0.597|10.237|
|SobolJoint|Sampling and search|63.03|2,188.613|1/1|100.0%|9.226|21.391|2,139.090|27.237|0|0|0|5.816|4.609|11.860|
|WadaPPR|Geometric|64.79|2,212.274|1/1|100.0%|0.068|21.699|2,169.943|29.892|0|0|0|0.186|0.017|12.234|
|STC|Numerical optimization|66.85|2,239.966|1/1|100.0%|3.246|14.764|1,476.359|35.646|0|0|0|68.069|183.101|476.791|
|PointGap|Numerical optimization|67.31|2,246.108|1/1|100.0%|18.029|22.134|2,213.439|24.520|0|0|0|3.086|0.859|4.204|
|FuzzyGoal|Numerical optimization|72.87|2,320.823|1/1|100.0%|39.893|21.692|2,169.207|24.259|0|0|0|6.664|3.009|117.684|
|TEB|Sampling and search|82.09|2,444.515|30/30|100.0%|36.505|23.890|2,389.029|35.920|0|0|0|0.683|0.420|18.463|
|BetaPark|Geometric|84.20|2,472.848|1/1|100.0%|0.384|24.241|2,424.071|36.108|0|0|0|1.419|0.583|10.668|
|LIOM|Numerical optimization|84.45|2,476.242|1/1|100.0%|15.330|22.719|2,271.924|33.386|0|0|0|71.271|15.377|84.284|
|HA&#42;+CG|Sampling and search|87.09|2,511.622|1/1|100.0%|0.584|24.088|2,408.834|36.213|0|0|0|2.477|0.441|63.657|
|TopoAVP|Sampling and search|97.88|2,656.496|1/1|100.0%|18.078|26.165|2,616.477|25.880|0|0|0|2.052|3.122|8.966|
|RegionInit|Numerical optimization|102.89|2,723.795|1/1|100.0%|28.159|23.256|2,325.569|50.769|0|0|0|22.716|45.614|279.128|
|GuoStrategy|Sampling and search|103.81|2,736.212|1/1|100.0%|0.563|26.866|2,686.603|36.535|0|0|0|1.142|0.011|11.921|
|CaoNeighbor|Numerical optimization|105.02|2,752.341|1/1|100.0%|3.096|25.512|2,551.162|24.658|0|0|0|10.766|4.445|161.311|
|SLiFS|Numerical optimization|113.26|2,863.018|1/1|100.0%|31.373|26.707|2,670.728|22.865|0|0|0|21.550|9.943|137.932|
|IPDDP|Numerical optimization|132.95|3,127.295|1/1|100.0%|3.182|29.504|2,950.378|23.697|0|0|0|7.538|7.566|138.116|
|HuaTunnel|Numerical optimization|134.64|3,150.090|1/1|100.0%|15.670|29.096|2,909.627|37.483|0|0|0|9.648|3.782|189.551|
|TPCKC|Numerical optimization|134.65|3,150.144|1/1|100.0%|30.014|12.534|1,253.394|32.336|0|0|0|116.040|72.536|1,675.837|
|BiRRT_HC|Geometric|143.07|3,263.162|30/30|100.0%|0.017|31.919|3,191.897|52.826|0|0|0|2.314|1.637|14.487|
|DPGrid|Sampling and search|144.52|3,282.738|1/1|100.0%|75.053|30.079|3,007.858|41.311|0|0|0|7.300|0.326|225.944|
|TDR_OBCA|Numerical optimization|146.43|3,308.315|1/1|100.0%|23.286|24.028|2,402.827|27.483|0|0|0|25.292|90.016|762.697|
|BackCC|Sampling and search|152.43|3,388.911|1/1|100.0%|0.383|33.366|3,336.618|47.289|0|0|0|1.634|0.118|3.252|
|BicchiTangents|Sampling and search|158.40|3,469.029|1/1|100.0%|0.190|16.647|1,664.737|29.159|0|0|0|156.740|140.168|1,478.226|
|CC_PRM|Geometric|175.73|3,701.695|30/30|100.0%|0.099|36.450|3,645.049|48.092|0|0|0|1.964|0.444|6.146|
|RTR_TTS|Geometric|192.92|3,932.457|30/30|100.0%|0.041|39.040|3,904.048|17.808|0|0|0|4.888|1.17e-10|5.713|
|KinoDeform|Numerical optimization|219.43|4,288.284|29/30|96.7%|3.965|42.161|4,216.062|70.797|0|0|0|0.672|0.107|0.645|
|BiRRT_HCR|Geometric|234.30|4,487.974|30/30|100.0%|0.055|44.148|4,414.829|60.467|0|0|0|2.767|0.328|9.583|
|RITP|Numerical optimization|256.12|4,780.970|1/1|100.0%|0.433|47.509|4,750.854|29.391|0|0|0|0.264|0.054|0.406|
|DL_IAPS_PJSO|Numerical optimization|261.10|4,847.699|1/1|100.0%|1.224|48.119|4,811.880|27.908|0|0|0|1.708|1.500|4.704|
|DirectMap|Sampling and search|267.19|4,929.561|1/1|100.0%|3.256|22.265|2,226.462|37.932|0|0|0|601.583|158.929|1,904.653|
|ArtRef|Numerical optimization|288.09|5,210.076|1/1|100.0%|7.421|51.467|5,146.669|30.498|0|0|0|4.615|0.854|27.440|
|GearQP|Sampling and search|305.06|5,437.863|1/1|100.0%|0.943|50.308|5,030.826|28.204|0|0|0|32.940|13.485|332.408|
|CPRM|Sampling and search|394.49|6,638.499|30/30|100.0%|8.883|62.186|6,218.610|65.789|0|0|0|61.467|64.018|228.614|
|HJBA|Sampling and search|483.26|7,830.280|30/30|100.0%|57.314|25.589|2,558.870|42.360|0|13|0|276.083|320.672|4,632.295|
|LamirauxSmooth|Geometric|523.16|8,365.857|30/30|100.0%|1.282|81.701|8,170.133|148.667|0|0|0|8.148|1.41e-05|38.910|
|IMPlanner|Sampling and search|605.68|9,473.754|1/1|100.0%|0.050|22.830|2,282.971|42.237|0|0|0|358.857|384.442|6,405.245|
|NeuralFieldParking|Simulation-based|614.93|9,597.961|1/1|100.0%|4.062|18.425|1,842.469|28.098|0|0|0|149.723|913.146|6,664.524|
|PrAC|Sampling and search|615.02|9,599.152|1/1|100.0%|0.048|27.744|2,774.397|47.924|0|0|0|521.435|125.516|6,129.879|
|Sinusoid_RTR|Geometric|663.83|10,254.466|6/30|20.0%|2.111|100.335|10,033.477|173.853|0|0|0|1.283|2.855|42.997|
|AntiY|Sampling and search|698.22|10,716.059|1/1|100.0%|0.080|20.104|2,010.432|35.143|0|0|0|226.823|196.220|8,247.441|
|StateRoadmap|Sampling and search|773.22|11,722.902|1/1|100.0%|7.368|18.445|1,844.496|29.927|0|0|0|705.814|752.517|8,390.146|
|SlotLoop|Knowledge-based|782.94|11,853.474|1/1|100.0%|0.161|27.209|2,720.912|49.023|0|0|0|1,537.229|832.719|6,713.591|
|OSEHS|Sampling and search|1,794.94|25,439.511|1/1|100.0%|11.883|18.316|1,831.562|28.180|0|0|0|436.823|2,479.524|20,663.423|
|SmoothBiRRT|Sampling and search|2,296.44|32,172.109|30/30|100.0%|9.359|31.318|3,131.781|50.928|0|4|0|1,525.053|1,454.759|26,009.587|
|HOPE|Learning-based|3,271.12|45,257.236|30/30|100.0%|0.753|24.455|2,445.456|41.336|0|0|0|834.144|3,130.830|38,805.469|
|LaumondRS|Geometric|3,909.61|53,828.916|30/30|100.0%|0.461|18.264|1,826.419|26.773|0|0|0|1,963.473|3,164.041|46,848.210|
|RRTStarConnect|Sampling and search|4,228.16|58,105.500|30/30|100.0%|0.053|26.783|2,678.306|44.673|0|2|0|1,198.473|2,179.852|52,004.196|
|SCPSM|Sampling and search|4,515.43|61,962.120|1/1|100.0%|0.585|42.060|4,205.962|74.181|0|0|0|1,764.917|3,971.861|51,945.199|
|WGRRT|Sampling and search|7,672.24|104,342.120|30/30|100.0%|0.116|31.549|3,154.929|50.480|0|4|0|2,121.561|3,450.113|95,565.036|
|PointPotentialOCP|Numerical optimization|—|—|1/1|100.0%|7.545|—|—|—|0|1|0|—|—|—|
|BL_Dijkstra|Sampling and search|—|—|1/1|100.0%|12.509|—|—|—|0|1|0|—|—|—|
|H_OBCA|Numerical optimization|—|—|1/1|100.0%|15.806|—|—|—|0|1|0|—|—|—|
|GuidanceRules|Knowledge-based|—|—|0/1|0.0%|0.021|—|—|—|1|—|—|—|—|—|
|DFTPAV_Path|Numerical optimization|—|—|0/1|0.0%|4.804|—|—|—|0|—|—|—|—|—|
|FeedbackParking|Simulation-based|—|—|0/1|0.0%|12.986|—|—|—|0|—|—|—|—|—|
|GraphBellman|Sampling and search|—|—|0/1|0.0%|18.130|—|—|—|0|—|—|—|—|—|
|Eta3|Numerical optimization|—|—|0/1|0.0%|55.811|—|—|—|0|—|—|—|—|—|
|BIAGT|Sampling and search|—|—|0/1|0.0%|97.059|—|—|—|0|—|—|—|—|—|

[Case data](cases/Case08.mat) · [Plot data](figures/data/HA_CG_08_01.npz) · [Cost key](#cost-of-a-contact-free-execution) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-09)

### Case 09

**Pillar choice · two-sided parking approach.** A pillar interrupts the approach to a curbside slot. The open apron allows approaches on either side of the pillar.

![Case 09. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-09.png)

**Case reference cost 1,696.951** · HullLocal, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Stalled|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|HullLocal|Numerical optimization|**0**|1,696.951|1/1|100.0%|83.639|16.841|1,684.050|10.750|0|0|0|0.417|0.073|1.660|
|TopoAVP|Sampling and search|18.56|2,011.940|1/1|100.0%|16.842|19.814|1,981.373|22.501|0|0|0|2.059|0.348|5.658|
|BOMP|Numerical optimization|20.48|2,044.414|1/1|100.0%|93.526|18.344|1,834.380|13.578|0|0|0|0.204|0.024|196.228|
|VPF|Numerical optimization|40.28|2,380.523|1/1|100.0%|28.645|22.838|2,283.850|42.054|0|0|0|4.910|2.409|47.300|
|SobolJoint|Sampling and search|44.65|2,454.609|1/1|100.0%|8.951|24.033|2,403.291|33.376|0|0|0|4.379|3.432|10.131|
|CubicSDO|Numerical optimization|47.19|2,497.784|1/1|100.0%|25.419|24.549|2,454.942|25.312|0|0|0|2.645|2.285|12.601|
|DPGrid|Sampling and search|47.27|2,499.163|1/1|100.0%|88.662|23.847|2,384.670|25.614|0|0|0|2.934|1.809|84.136|
|FanMSDF|Numerical optimization|55.46|2,638.011|1/1|100.0%|36.384|25.490|2,549.024|39.913|0|0|0|4.710|4.682|39.682|
|SigPark|Numerical optimization|59.25|2,702.408|1/1|100.0%|25.009|25.071|2,507.142|24.957|0|0|0|2.385|1.199|166.726|
|GHATarget|Sampling and search|68.27|2,855.536|1/1|100.0%|1.672|23.160|2,315.990|25.630|0|0|0|35.619|7.915|470.382|
|SLiFS|Numerical optimization|72.46|2,926.560|1/1|100.0%|42.397|26.976|2,697.626|38.621|0|0|0|26.888|11.159|152.267|
|WadaPPR|Geometric|73.46|2,943.565|1/1|100.0%|2.569|28.606|2,860.588|44.752|0|0|0|9.012|0.377|28.836|
|JuniorCG|Sampling and search|82.46|3,096.307|1/1|100.0%|23.270|30.371|3,037.123|47.672|0|0|0|2.388|0.246|8.879|
|StateRoadmap|Sampling and search|85.58|3,149.163|1/1|100.0%|2.842|13.378|1,337.829|22.993|0|0|0|212.571|13.933|1,561.836|
|DirectMap|Sampling and search|103.52|3,453.680|1/1|100.0%|4.832|27.643|2,764.265|45.333|0|0|0|524.379|97.172|22.531|
|CaoNeighbor|Numerical optimization|109.77|3,559.622|1/1|100.0%|25.498|33.394|3,339.377|35.122|0|0|0|15.933|7.056|162.135|
|GuoStrategy|Sampling and search|112.02|3,597.932|1/1|100.0%|1.003|35.233|3,523.331|43.848|0|0|0|0.092|0.025|30.637|
|BicchiTangents|Sampling and search|117.08|3,683.804|1/1|100.0%|0.228|14.736|1,473.608|24.147|0|0|0|37.273|169.904|1,978.873|
|KinoDeform|Numerical optimization|122.73|3,779.582|29/30|96.7%|5.681|37.216|3,721.607|55.614|0|0|0|1.071|0.124|1.165|
|STC|Numerical optimization|130.34|3,908.727|1/1|100.0%|28.252|33.620|3,362.020|87.062|0|0|0|33.490|17.525|408.631|
|BetaPark|Geometric|137.38|4,028.209|1/1|100.0%|23.070|39.713|3,971.299|51.535|0|0|0|1.194|0.634|3.547|
|BiRRT_HC|Geometric|138.30|4,043.876|30/30|100.0%|0.035|39.578|3,957.789|65.374|0|0|0|0.926|0.595|19.192|
|TEB|Sampling and search|139.09|4,057.208|30/30|100.0%|49.926|39.869|3,986.874|51.027|0|0|0|2.548|0.381|16.377|
|HA&#42;+CG|Sampling and search|142.58|4,116.534|1/1|100.0%|23.381|40.584|4,058.368|51.928|0|0|0|0.524|0.033|5.682|
|LIOM|Numerical optimization|167.77|4,543.942|1/1|100.0%|89.277|38.905|3,890.529|99.436|0|0|0|80.103|11.459|462.415|
|CC_PRM|Geometric|184.54|4,828.465|30/30|100.0%|0.224|47.601|4,760.058|57.430|0|0|0|1.893|0.209|8.874|
|BackCC|Sampling and search|189.46|4,911.955|1/1|100.0%|23.095|48.438|4,843.825|62.016|0|0|0|2.259|2.232|1.623|
|GearQP|Sampling and search|204.30|5,163.818|1/1|100.0%|23.461|47.878|4,787.845|37.821|0|0|0|14.177|6.236|317.739|
|HJBA|Sampling and search|210.69|5,272.200|30/30|100.0%|52.821|16.947|1,694.734|28.896|0|23|0|57.889|216.139|3,274.541|
|LianEHA|Sampling and search|221.04|5,447.923|1/1|100.0%|38.448|41.722|4,172.232|104.345|0|0|0|195.850|19.805|955.692|
|BiRRT_HCR|Geometric|234.02|5,668.222|30/30|100.0%|0.120|55.766|5,576.624|72.447|0|0|0|3.143|0.154|15.855|
|DL_IAPS_PJSO|Numerical optimization|256.34|6,046.951|1/1|100.0%|38.889|59.999|5,999.902|39.419|0|0|0|0.979|0.795|5.856|
|RITP|Numerical optimization|257.92|6,073.645|1/1|100.0%|23.357|60.319|6,031.890|40.717|0|0|0|0.408|0.030|0.600|
|CPRM|Sampling and search|280.11|6,450.237|30/30|100.0%|20.499|60.699|6,069.940|63.709|0|0|0|72.795|71.228|172.565|
|ArtRef|Numerical optimization|295.91|6,718.459|1/1|100.0%|29.309|66.177|6,617.738|42.837|0|0|0|9.182|0.852|47.850|
|HuaTunnel|Numerical optimization|401.29|8,506.690|1/1|100.0%|35.000|79.253|7,925.260|48.082|0|0|0|6.675|1.310|525.363|
|SCPSM|Sampling and search|403.36|8,541.783|1/1|100.0%|0.494|29.226|2,922.584|48.202|0|0|0|29.162|3.721|5,538.115|
|IMPlanner|Sampling and search|405.13|8,571.767|1/1|100.0%|0.280|26.112|2,611.159|45.911|0|0|0|10.058|4.875|5,899.765|
|PrAC|Sampling and search|499.84|10,179.003|1/1|100.0%|0.429|43.072|4,307.152|79.123|0|0|0|77.305|27.690|5,687.732|
|SlotLoop|Knowledge-based|618.76|12,197.080|1/1|100.0%|0.882|25.571|2,557.064|44.451|0|0|0|1,204.287|526.307|7,864.971|
|Sinusoid_RTR|Geometric|731.45|14,109.337|9/30|30.0%|4.119|137.581|13,758.089|267.344|0|0|0|2.182|1.307|80.415|
|RTR_TTS|Geometric|1,101.87|20,395.149|20/30|66.7%|6.867|201.328|20,132.776|219.719|0|0|0|1.337|0.415|40.901|
|SmoothBiRRT|Sampling and search|1,194.17|21,961.392|23/30|76.7%|40.837|33.470|3,346.969|56.184|0|11|0|402.571|438.117|17,717.550|
|RRTStarConnect|Sampling and search|1,373.33|25,001.646|30/30|100.0%|0.077|32.816|3,281.573|55.433|0|22|0|209.901|595.902|20,858.837|
|AntiY|Sampling and search|2,008.63|35,782.400|1/1|100.0%|0.662|23.188|2,318.758|38.379|0|0|0|3.904|7.594|33,413.765|
|LamirauxSmooth|Geometric|3,304.93|57,779.968|30/30|100.0%|89.382|541.740|54,174.021|3,431.267|0|0|0|0.665|0.158|173.857|
|HOPE|Learning-based|4,523.49|78,458.351|29/30|96.7%|14.976|658.206|65,820.579|1,759.619|0|11|0|1,277.689|706.697|8,893.767|
|WGRRT|Sampling and search|11,266.76|192,888.384|30/30|100.0%|0.826|45.228|4,522.838|77.794|0|27|0|2,602.977|3,777.013|181,907.763|
|OSEHS|Sampling and search|—|—|1/1|100.0%|4.682|—|—|—|0|1|0|—|—|—|
|NeuralFieldParking|Simulation-based|—|—|1/1|100.0%|8.049|—|—|—|0|1|0|—|—|—|
|BIAGT|Sampling and search|—|—|1/1|100.0%|12.522|—|—|—|0|1|0|—|—|—|
|BL_Dijkstra|Sampling and search|—|—|1/1|100.0%|21.489|—|—|—|0|1|0|—|—|—|
|LaumondRS|Geometric|—|—|30/30|100.0%|23.230|—|—|—|0|30|0|—|—|—|
|ReducedSeed|Numerical optimization|—|—|1/1|100.0%|24.222|—|—|—|0|1|0|—|—|—|
|TriangleArea|Numerical optimization|—|—|1/1|100.0%|26.246|—|—|—|0|1|0|—|—|—|
|AnytimePSRO|Numerical optimization|—|—|1/1|100.0%|26.379|—|—|—|0|1|0|—|—|—|
|SuGlobal|Numerical optimization|—|—|1/1|100.0%|26.943|—|—|—|0|1|0|—|—|—|
|H_OBCA|Numerical optimization|—|—|1/1|100.0%|28.874|—|—|—|0|1|0|—|—|—|
|FuzzyGoal|Numerical optimization|—|—|1/1|100.0%|45.712|—|—|—|0|1|0|—|—|—|
|RegionInit|Numerical optimization|—|—|1/1|100.0%|51.535|—|—|—|0|1|0|—|—|—|
|PointGap|Numerical optimization|—|—|1/1|100.0%|64.611|—|—|—|0|1|0|—|—|—|
|GuidanceRules|Knowledge-based|—|—|0/1|0.0%|0.018|—|—|—|1|—|—|—|—|—|
|FeedbackParking|Simulation-based|—|—|0/1|0.0%|0.168|—|—|—|0|—|—|—|—|—|
|GraphBellman|Sampling and search|—|—|0/1|0.0%|24.367|—|—|—|0|—|—|—|—|—|
|IPDDP|Numerical optimization|—|—|0/1|0.0%|25.510|—|—|—|0|—|—|—|—|—|
|DFTPAV_Path|Numerical optimization|—|—|0/1|0.0%|32.411|—|—|—|0|—|—|—|—|—|
|IndirectOCP|Numerical optimization|—|—|0/1|0.0%|61.266|—|—|—|0|—|—|—|—|—|
|TPCKC|Numerical optimization|—|—|0/1|0.0%|81.908|—|—|—|0|—|—|—|—|—|
|HyperplaneOCP|Numerical optimization|—|—|0/1|0.0%|114.563|—|—|—|0|—|—|—|—|—|
|TDR_OBCA|Numerical optimization|—|—|0/1|0.0%|115.309|—|—|—|0|—|—|—|—|—|
|SE2_NMPC|Numerical optimization|—|—|0/1|0.0%|115.383|—|—|—|0|—|—|—|—|—|
|Eta3|Numerical optimization|—|—|0/1|0.0%|118.571|—|—|—|0|—|—|—|—|—|
|PointPotentialOCP|Numerical optimization|—|—|0/1|0.0%|120.926|—|—|—|0|—|—|—|—|—|

[Case data](cases/Case09.mat) · [Plot data](figures/data/HA_CG_09_01.npz) · [Cost key](#cost-of-a-contact-free-execution) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-10)

### Case 10

**Wall-side bay · parking at aisle end.** A side wall bounds the bay at the end of the aisle. The goal leaves about 0.51 m behind the vehicle at the back wall.

![Case 10. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-10.png)

**Case reference cost 1,191.544** · IndirectOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Stalled|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|IndirectOCP|Numerical optimization|**0**|1,191.544|1/1|100.0%|33.560|11.671|1,167.077|21.472|0|0|0|0.492|0.034|2.470|
|TPCKC|Numerical optimization|5.12|1,252.551|1/1|100.0%|84.611|11.481|1,148.091|18.299|0|0|0|14.021|2.424|69.716|
|TopoAVP|Sampling and search|27.01|1,513.345|1/1|100.0%|12.867|14.965|1,496.540|13.293|0|0|0|1.294|0.048|2.170|
|VPF|Numerical optimization|32.62|1,580.166|1/1|100.0%|17.269|15.081|1,508.070|27.022|0|0|0|1.639|3.743|39.693|
|SobolJoint|Sampling and search|34.83|1,606.561|1/1|100.0%|2.888|15.837|1,583.700|15.481|0|0|0|0.205|0.022|7.153|
|AnytimePSRO|Numerical optimization|40.02|1,668.443|1/1|100.0%|18.038|15.249|1,524.898|17.200|0|0|0|9.572|3.863|112.910|
|ReducedSeed|Numerical optimization|44.55|1,722.342|1/1|100.0%|17.088|15.134|1,513.377|32.400|0|0|0|9.344|7.353|159.868|
|HullLocal|Numerical optimization|46.17|1,741.648|1/1|100.0%|80.565|17.304|1,730.408|9.062|0|0|0|0.460|0.017|1.702|
|RegionInit|Numerical optimization|48.55|1,769.992|1/1|100.0%|33.392|14.906|1,490.647|32.844|0|0|0|8.728|7.446|230.326|
|PointGap|Numerical optimization|48.91|1,774.331|1/1|100.0%|19.921|17.527|1,752.695|17.323|0|0|0|1.275|0.058|2.979|
|CubicSDO|Numerical optimization|60.92|1,917.382|1/1|100.0%|16.928|18.770|1,877.021|22.529|0|0|0|0.636|2.087|15.109|
|SuGlobal|Numerical optimization|65.41|1,970.959|1/1|100.0%|17.882|18.682|1,868.248|18.915|0|0|0|6.011|2.041|75.745|
|SigPark|Numerical optimization|70.14|2,027.325|1/1|100.0%|18.306|18.759|1,875.920|21.821|0|0|0|5.447|1.898|122.239|
|GHATarget|Sampling and search|85.05|2,204.924|1/1|100.0%|1.403|19.504|1,950.428|11.806|0|0|0|132.129|2.161|108.400|
|FanMSDF|Numerical optimization|88.87|2,250.478|1/1|100.0%|25.146|22.269|2,226.916|17.259|0|0|0|0.975|0.078|5.249|
|JuniorCG|Sampling and search|95.22|2,326.141|1/1|100.0%|15.888|22.745|2,274.536|33.906|0|0|0|1.701|0.200|15.798|
|TriangleArea|Numerical optimization|100.44|2,388.300|1/1|100.0%|20.260|15.197|1,519.690|32.588|0|0|0|8.698|5.800|821.525|
|FuzzyGoal|Numerical optimization|114.84|2,559.913|1/1|100.0%|39.963|24.500|2,450.000|10.688|0|0|0|5.309|2.456|91.461|
|GearQP|Sampling and search|115.41|2,566.751|1/1|100.0%|16.179|24.072|2,407.182|24.202|0|0|0|6.147|0.297|128.923|
|GuoStrategy|Sampling and search|116.96|2,585.131|1/1|100.0%|0.890|25.473|2,547.280|34.159|0|0|0|1.864|2.54e-05|1.828|
|SlotLoop|Knowledge-based|118.24|2,600.379|1/1|100.0%|0.043|22.083|2,208.303|30.409|0|0|0|61.210|14.669|285.788|
|DPGrid|Sampling and search|123.20|2,659.571|1/1|100.0%|5.951|24.905|2,490.466|22.783|0|0|0|1.669|1.611|143.042|
|SLiFS|Numerical optimization|147.40|2,947.828|1/1|100.0%|33.862|26.691|2,669.128|42.679|0|0|0|12.617|3.571|219.833|
|AntiY|Sampling and search|147.75|2,952.023|1/1|100.0%|0.049|25.056|2,505.562|38.901|0|0|0|76.019|12.790|318.751|
|CaoNeighbor|Numerical optimization|148.25|2,957.968|1/1|100.0%|16.585|28.376|2,837.567|20.491|0|0|0|5.349|2.824|91.737|
|DFTPAV_Path|Numerical optimization|149.44|2,972.133|1/1|100.0%|25.067|29.210|2,921.001|34.904|0|0|0|7.649|0.045|8.534|
|WadaPPR|Geometric|158.28|3,077.532|1/1|100.0%|8.338|29.616|2,961.634|37.827|0|0|0|0.084|0.018|77.969|
|BackCC|Sampling and search|160.40|3,102.838|1/1|100.0%|15.793|30.646|3,064.562|33.819|0|0|0|2.533|0.051|1.873|
|IPDDP|Numerical optimization|186.50|3,413.798|1/1|100.0%|18.021|32.607|3,260.679|24.529|0|0|0|17.233|4.417|106.939|
|BetaPark|Geometric|190.11|3,456.801|1/1|100.0%|15.783|34.077|3,407.714|36.104|0|0|0|6.692|1.730|4.561|
|TEB|Sampling and search|190.38|3,460.013|30/30|100.0%|38.511|34.143|3,414.339|35.528|0|0|0|3.308|0.162|6.678|
|HA&#42;+CG|Sampling and search|198.82|3,560.601|1/1|100.0%|16.146|34.874|3,487.405|36.725|0|0|0|0.806|0.145|35.520|
|KinoDeform|Numerical optimization|241.74|4,072.027|29/30|96.7%|7.311|40.154|4,015.355|55.738|0|0|0|0.333|0.038|0.562|
|RITP|Numerical optimization|250.98|4,182.069|1/1|100.0%|15.962|41.578|4,157.840|23.298|0|0|0|0.218|0.065|0.648|
|DL_IAPS_PJSO|Numerical optimization|272.52|4,438.744|1/1|100.0%|16.169|44.116|4,411.618|24.327|0|0|0|0.145|0.167|2.487|
|CC_PRM|Geometric|351.71|5,382.313|30/30|100.0%|0.461|53.073|5,307.329|63.010|0|0|0|2.114|0.183|9.678|
|LaumondRS|Geometric|356.90|5,444.155|30/30|100.0%|15.966|15.633|1,563.321|23.727|0|29|0|5.691|49.142|3,802.273|
|LamirauxSmooth|Geometric|374.35|5,652.071|30/30|100.0%|16.443|55.307|5,530.713|101.250|0|0|0|14.288|0.310|5.511|
|BiRRT_HC|Geometric|378.28|5,698.941|30/30|100.0%|0.039|55.728|5,572.762|93.365|0|0|0|2.974|0.656|29.185|
|ArtRef|Numerical optimization|381.53|5,737.665|1/1|100.0%|21.895|56.705|5,670.503|24.536|0|0|0|0.739|8.940|32.945|
|WGRRT|Sampling and search|403.15|5,995.206|29/30|96.7%|3.754|37.675|3,767.547|63.456|0|23|0|143.204|343.534|1,677.465|
|RTR_TTS|Geometric|408.84|6,063.046|30/30|100.0%|0.032|60.272|6,027.205|25.158|0|0|0|5.175|3.87e-10|5.509|
|LianEHA|Sampling and search|460.18|6,674.832|1/1|100.0%|33.480|60.848|6,084.752|37.603|0|0|0|72.475|17.018|462.984|
|BiRRT_HCR|Geometric|507.51|7,238.717|30/30|100.0%|0.158|71.282|7,128.246|92.001|0|0|0|2.056|0.154|16.261|
|SCPSM|Sampling and search|538.02|7,602.238|1/1|100.0%|1.481|31.479|3,147.910|51.094|0|0|0|2.544|0.069|4,400.621|
|LIOM|Numerical optimization|578.97|8,090.249|1/1|100.0%|52.575|74.116|7,411.642|111.763|0|0|0|44.526|0.819|521.498|
|CPRM|Sampling and search|585.94|8,173.320|30/30|100.0%|10.080|79.271|7,927.092|81.955|0|0|0|3.521|5.728|155.024|
|PrAC|Sampling and search|596.17|8,295.193|1/1|100.0%|0.600|35.844|3,584.414|59.793|0|0|0|9.224|0.001|4,641.762|
|StateRoadmap|Sampling and search|948.36|12,491.696|1/1|100.0%|2.198|35.273|3,527.350|71.960|0|0|0|373.675|756.530|7,762.181|
|Sinusoid_RTR|Geometric|975.91|12,819.927|8/30|26.7%|6.141|125.504|12,550.391|204.416|0|0|0|3.413|0.457|61.250|
|HOPE|Learning-based|1,031.77|13,485.565|24/30|80.0%|20.865|61.719|6,171.867|122.821|0|12|0|184.461|461.836|6,544.580|
|SmoothBiRRT|Sampling and search|1,190.24|15,373.755|12/30|40.0%|75.445|33.928|3,392.758|55.225|0|7|0|150.703|252.610|11,522.460|
|IMPlanner|Sampling and search|1,381.49|17,652.593|1/1|100.0%|6.847|38.863|3,886.286|70.036|0|0|0|661.557|141.810|12,892.903|
|RRTStarConnect|Sampling and search|2,775.29|34,260.292|30/30|100.0%|0.112|39.666|3,966.636|65.008|0|11|0|80.528|203.823|29,944.297|
|BicchiTangents|Sampling and search|—|—|1/1|100.0%|0.205|—|—|—|0|1|0|—|—|—|
|BIAGT|Sampling and search|—|—|1/1|100.0%|3.717|—|—|—|0|1|0|—|—|—|
|NeuralFieldParking|Simulation-based|—|—|1/1|100.0%|7.340|—|—|—|0|1|0|—|—|—|
|BL_Dijkstra|Sampling and search|—|—|1/1|100.0%|7.598|—|—|—|0|1|0|—|—|—|
|H_OBCA|Numerical optimization|—|—|1/1|100.0%|19.429|—|—|—|0|1|0|—|—|—|
|PointPotentialOCP|Numerical optimization|—|—|1/1|100.0%|26.280|—|—|—|0|1|0|—|—|—|
|TDR_OBCA|Numerical optimization|—|—|1/1|100.0%|40.237|—|—|—|0|1|0|—|—|—|
|HJBA|Sampling and search|—|—|30/30|100.0%|51.342|—|—|—|0|30|0|—|—|—|
|Eta3|Numerical optimization|—|—|1/1|100.0%|55.686|—|—|—|0|1|0|—|—|—|
|BOMP|Numerical optimization|—|—|1/1|100.0%|57.967|—|—|—|0|1|0|—|—|—|
|GuidanceRules|Knowledge-based|—|—|0/1|0.0%|0.017|—|—|—|1|—|—|—|—|—|
|DirectMap|Sampling and search|—|—|0/1|0.0%|1.641|—|—|—|0|—|—|—|—|—|
|FeedbackParking|Simulation-based|—|—|0/1|0.0%|14.176|—|—|—|0|—|—|—|—|—|
|GraphBellman|Sampling and search|—|—|0/1|0.0%|23.417|—|—|—|0|—|—|—|—|—|
|STC|Numerical optimization|—|—|0/1|0.0%|24.779|—|—|—|0|—|—|—|—|—|
|HuaTunnel|Numerical optimization|—|—|0/1|0.0%|25.989|—|—|—|0|—|—|—|—|—|
|OSEHS|Sampling and search|—|—|0/1|0.0%|97.039|—|—|—|0|—|—|—|—|—|
|SE2_NMPC|Numerical optimization|—|—|0/1|0.0%|107.035|—|—|—|0|—|—|—|—|—|
|HyperplaneOCP|Numerical optimization|—|—|0/1|0.0%|107.588|—|—|—|0|—|—|—|—|—|

[Case data](cases/Case10.mat) · [Plot data](figures/data/HA_CG_10_01.npz) · [Cost key](#cost-of-a-contact-free-execution) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-11)

### Case 11

**Tandem carport · rear position parking.** The target lies behind an occupied tandem space. Four roof-support columns constrain the approach along the sides of the carport.

![Case 11. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-11.png)

**Case reference cost 912.149** · IndirectOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Stalled|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|IndirectOCP|Numerical optimization|**0**|912.149|1/1|100.0%|11.376|8.872|887.184|22.470|0|0|0|1.522|0.066|0.907|
|HyperplaneOCP|Numerical optimization|0.07|912.802|1/1|100.0%|80.283|8.734|873.358|21.241|0|0|0|1.395|2.984|13.824|
|TPCKC|Numerical optimization|11.00|1,012.529|1/1|100.0%|55.761|8.929|892.874|21.181|0|0|0|14.498|1.114|82.862|
|H_OBCA|Numerical optimization|27.17|1,160.004|1/1|100.0%|14.677|11.387|1,138.653|16.219|0|0|0|2.076|0.303|2.752|
|PointGap|Numerical optimization|29.75|1,183.487|1/1|100.0%|6.972|11.650|1,165.008|16.039|0|0|0|1.443|0.015|0.981|
|AnytimePSRO|Numerical optimization|29.87|1,184.628|1/1|100.0%|15.356|10.622|1,062.190|19.549|0|0|0|28.728|19.037|55.124|
|TriangleArea|Numerical optimization|30.54|1,190.681|1/1|100.0%|5.999|10.503|1,050.298|23.332|0|0|0|32.236|29.506|55.309|
|ReducedSeed|Numerical optimization|31.27|1,197.419|1/1|100.0%|2.523|10.537|1,053.696|23.384|0|0|0|33.360|31.010|55.970|
|Eta3|Numerical optimization|33.97|1,222.026|1/1|100.0%|16.391|11.963|1,196.271|21.175|0|0|0|1.742|0.233|2.605|
|BOMP|Numerical optimization|42.78|1,302.410|1/1|100.0%|7.727|12.557|1,255.723|17.271|0|0|0|1.086|0.194|28.135|
|FanMSDF|Numerical optimization|48.12|1,351.110|1/1|100.0%|10.247|13.201|1,320.123|20.043|0|0|0|2.433|0.182|8.330|
|VPF|Numerical optimization|52.47|1,390.716|1/1|100.0%|25.592|13.521|1,352.113|20.919|0|0|0|1.091|4.991|11.602|
|HullLocal|Numerical optimization|54.68|1,410.881|1/1|100.0%|25.612|13.935|1,393.511|15.080|0|0|0|1.552|0.034|0.705|
|SobolJoint|Sampling and search|56.25|1,425.236|1/1|100.0%|8.344|13.966|1,396.610|23.042|0|0|0|0.551|0.150|4.883|
|CubicSDO|Numerical optimization|60.96|1,468.185|1/1|100.0%|2.438|14.403|1,440.290|16.527|0|0|0|0.771|2.974|7.623|
|SigPark|Numerical optimization|78.54|1,628.517|1/1|100.0%|3.112|15.221|1,522.053|16.394|0|0|0|23.681|10.316|56.074|
|HuaTunnel|Numerical optimization|83.00|1,669.215|1/1|100.0%|6.997|15.837|1,583.670|16.343|0|0|0|23.189|2.083|43.929|
|JuniorCG|Sampling and search|92.73|1,757.982|1/1|100.0%|0.887|17.325|1,732.517|23.029|0|0|0|0.671|0.135|1.631|
|TopoAVP|Sampling and search|99.76|1,822.067|1/1|100.0%|27.857|17.684|1,768.378|17.549|0|0|0|1.605|0.340|34.196|
|BackCC|Sampling and search|101.82|1,840.853|1/1|100.0%|0.757|18.183|1,818.264|20.905|0|0|0|0.550|0.144|0.990|
|SuGlobal|Numerical optimization|107.67|1,894.228|1/1|100.0%|3.518|17.613|1,761.264|28.851|0|0|0|23.081|4.836|76.196|
|CaoNeighbor|Numerical optimization|115.24|1,963.307|1/1|100.0%|4.528|18.742|1,874.223|15.227|0|0|0|19.010|5.965|48.882|
|FuzzyGoal|Numerical optimization|116.80|1,977.498|1/1|100.0%|43.054|18.750|1,874.995|15.604|0|0|0|27.917|0.671|58.311|
|BicchiTangents|Sampling and search|117.01|1,979.431|1/1|100.0%|0.220|13.614|1,361.354|24.155|0|0|0|73.448|11.148|509.326|
|GearQP|Sampling and search|122.95|2,033.658|1/1|100.0%|1.099|19.180|1,917.953|26.872|0|0|0|23.683|4.499|60.651|
|TEB|Sampling and search|145.32|2,237.719|30/30|100.0%|29.646|22.092|2,209.160|23.724|0|0|0|2.402|0.067|2.365|
|RTR_TTS|Geometric|145.77|2,241.815|30/30|100.0%|0.059|22.005|2,200.503|25.764|0|0|0|4.672|4.38e-08|10.876|
|HA&#42;+CG|Sampling and search|149.36|2,274.550|1/1|100.0%|0.852|22.434|2,243.368|24.111|0|0|0|0.906|0.065|6.099|
|StateRoadmap|Sampling and search|151.35|2,292.704|1/1|100.0%|4.910|16.017|1,601.724|27.389|0|0|0|44.598|0.605|618.388|
|RegionInit|Numerical optimization|151.65|2,295.418|1/1|100.0%|12.461|16.550|1,654.998|47.472|0|0|0|48.740|11.226|532.982|
|IPDDP|Numerical optimization|153.89|2,315.894|1/1|100.0%|2.203|21.861|2,186.123|14.762|0|0|0|33.796|8.636|72.578|
|BetaPark|Geometric|157.18|2,345.850|1/1|100.0%|0.738|23.127|2,312.714|24.190|0|0|0|5.826|1.397|1.723|
|GuoStrategy|Sampling and search|161.37|2,384.073|1/1|100.0%|0.527|23.493|2,349.303|32.783|0|0|0|0.407|0.003|1.577|
|WadaPPR|Geometric|176.77|2,524.546|1/1|100.0%|1.351|24.388|2,438.792|31.456|0|0|0|9.086|1.02e-04|45.212|
|Sinusoid_RTR|Geometric|180.02|2,554.169|30/30|100.0%|0.331|24.892|2,489.172|35.401|0|0|0|1.309|0.704|27.583|
|TDR_OBCA|Numerical optimization|184.87|2,598.461|1/1|100.0%|9.272|23.303|2,330.278|20.816|0|0|0|27.844|15.728|203.795|
|DPGrid|Sampling and search|205.73|2,788.685|1/1|100.0%|22.634|25.662|2,566.170|25.271|0|0|0|0.040|0.006|197.198|
|SLiFS|Numerical optimization|207.86|2,808.185|1/1|100.0%|13.157|26.210|2,621.029|59.106|0|0|0|22.973|0.657|104.420|
|SlotLoop|Knowledge-based|224.00|2,955.350|1/1|100.0%|4.912|22.427|2,242.692|40.146|0|0|0|2.908|1.567|668.037|
|DirectMap|Sampling and search|230.94|3,018.636|1/1|100.0%|2.911|20.586|2,058.599|35.699|0|0|0|355.688|152.693|415.958|
|AntiY|Sampling and search|238.34|3,086.205|1/1|100.0%|3.698|19.877|1,987.729|33.958|0|0|0|0.714|1.673|1,062.131|
|NeuralFieldParking|Simulation-based|244.27|3,140.257|1/1|100.0%|4.323|18.601|1,860.080|30.963|0|0|0|150.473|161.607|937.135|
|OSEHS|Sampling and search|271.50|3,388.603|1/1|100.0%|0.719|19.377|1,937.740|30.603|0|0|0|170.432|446.358|803.470|
|KinoDeform|Numerical optimization|273.41|3,406.052|25/30|83.3%|10.762|33.526|3,352.571|52.327|0|0|0|0.520|0.233|0.400|
|RITP|Numerical optimization|292.06|3,576.186|1/1|100.0%|1.042|35.535|3,553.475|19.270|0|0|0|1.128|2.070|0.243|
|IMPlanner|Sampling and search|305.28|3,696.766|1/1|100.0%|0.269|19.697|1,969.659|30.021|0|0|0|41.695|2.817|1,652.573|
|ArtRef|Numerical optimization|315.66|3,791.438|1/1|100.0%|7.398|37.296|3,729.642|19.733|0|0|0|24.338|5.646|12.079|
|GHATarget|Sampling and search|387.10|4,443.048|1/1|100.0%|2.046|39.440|3,944.007|14.658|0|0|0|33.706|33.952|416.726|
|BiRRT_HC|Geometric|395.51|4,519.754|30/30|100.0%|0.033|44.225|4,422.480|76.632|0|0|0|1.353|1.146|18.143|
|CC_PRM|Geometric|404.36|4,600.515|30/30|100.0%|0.143|45.316|4,531.615|58.582|0|0|0|2.109|0.305|7.904|
|WGRRT|Sampling and search|414.12|4,689.543|28/30|93.3%|6.081|41.629|4,162.857|68.142|0|26|0|195.276|188.633|74.635|
|DL_IAPS_PJSO|Numerical optimization|416.39|4,710.221|1/1|100.0%|1.127|46.816|4,681.591|20.785|0|0|0|3.911|3.223|0.711|
|CPRM|Sampling and search|420.50|4,747.779|30/30|100.0%|9.525|44.530|4,452.981|46.198|0|0|0|17.201|17.176|214.223|
|BiRRT_HCR|Geometric|560.48|6,024.548|30/30|100.0%|0.095|59.306|5,930.584|77.378|0|0|0|3.021|0.268|13.298|
|PrAC|Sampling and search|563.36|6,050.787|1/1|100.0%|0.092|30.425|3,042.495|50.381|0|0|0|99.131|3.336|2,855.444|
|LianEHA|Sampling and search|581.17|6,213.311|1/1|100.0%|10.604|54.327|5,432.720|94.089|0|0|0|61.075|11.444|613.983|
|LamirauxSmooth|Geometric|1,076.03|10,727.128|30/30|100.0%|2.377|105.001|10,500.076|205.527|0|0|0|0.148|0.159|21.217|
|SmoothBiRRT|Sampling and search|3,534.35|33,150.720|30/30|100.0%|7.753|28.043|2,804.280|45.490|0|8|0|197.512|323.603|29,779.837|
|RRTStarConnect|Sampling and search|3,616.87|33,903.354|30/30|100.0%|0.085|31.805|3,180.545|52.496|0|21|0|402.677|528.729|29,738.907|
|HJBA|Sampling and search|4,482.92|41,803.048|30/30|100.0%|56.545|24.930|2,493.017|42.689|0|24|0|964.104|754.716|37,548.523|
|HOPE|Learning-based|4,578.86|42,678.150|28/30|93.3%|8.083|165.576|16,557.633|411.371|1|18|0|81.137|84.097|25,543.912|
|BIAGT|Sampling and search|—|—|1/1|100.0%|0.161|—|—|—|0|1|0|—|—|—|
|LaumondRS|Geometric|—|—|30/30|100.0%|0.951|—|—|—|0|30|0|—|—|—|
|SCPSM|Sampling and search|—|—|1/1|100.0%|4.613|—|—|—|0|1|0|—|—|—|
|PointPotentialOCP|Numerical optimization|—|—|1/1|100.0%|11.509|—|—|—|0|1|0|—|—|—|
|BL_Dijkstra|Sampling and search|—|—|1/1|100.0%|19.079|—|—|—|0|1|0|—|—|—|
|GuidanceRules|Knowledge-based|—|—|0/1|0.0%|0.002|—|—|—|0|—|—|—|—|—|
|FeedbackParking|Simulation-based|—|—|0/1|0.0%|4.493|—|—|—|0|—|—|—|—|—|
|STC|Numerical optimization|—|—|0/1|0.0%|15.165|—|—|—|0|—|—|—|—|—|
|GraphBellman|Sampling and search|—|—|0/1|0.0%|16.593|—|—|—|0|—|—|—|—|—|
|DFTPAV_Path|Numerical optimization|—|—|0/1|0.0%|23.213|—|—|—|0|—|—|—|—|—|
|SE2_NMPC|Numerical optimization|—|—|0/1|0.0%|94.521|—|—|—|0|—|—|—|—|—|
|LIOM|Numerical optimization|—|—|0/1|0.0%|101.819|—|—|—|0|—|—|—|—|—|

[Case data](cases/Case11.mat) · [Plot data](figures/data/HA_CG_11_01.npz) · [Cost key](#cost-of-a-contact-free-execution) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-12)

### Case 12

**Offset doorway · wall-side garage parking.** A 3.6 m opening leads into a garage. Its centerline lies 3.0 m from the wall-side target centerline, requiring lateral repositioning inside.

![Case 12. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-12.png)

**Case reference cost 1,148.482** · HyperplaneOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open rejects|Contact runs|Stalled|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|HyperplaneOCP|Numerical optimization|**0**|1,148.482|1/1|100.0%|42.350|11.212|1,121.180|21.824|0|0|0|0.192|1.804|3.482|
|SE2_NMPC|Numerical optimization|2.13|1,172.937|1/1|100.0%|39.263|11.146|1,114.636|23.170|0|0|0|3.633|5.598|25.900|
|IndirectOCP|Numerical optimization|2.68|1,179.225|1/1|100.0%|26.023|11.540|1,154.036|22.130|0|0|0|0.376|0.106|2.577|
|H_OBCA|Numerical optimization|14.40|1,313.817|1/1|100.0%|32.560|12.938|1,293.850|16.463|0|0|0|1.067|0.364|2.073|
|VPF|Numerical optimization|20.17|1,380.163|1/1|100.0%|36.559|12.518|1,251.780|20.275|0|0|0|12.430|13.087|82.591|
|AnytimePSRO|Numerical optimization|25.03|1,435.976|1/1|100.0%|19.023|12.143|1,214.338|21.094|0|0|0|5.045|37.861|157.638|
|ReducedSeed|Numerical optimization|25.88|1,445.679|1/1|100.0%|14.409|12.011|1,201.068|28.468|0|0|0|22.127|44.836|149.180|
|SobolJoint|Sampling and search|25.96|1,446.677|1/1|100.0%|4.267|14.207|1,420.688|17.575|0|0|0|2.205|0.635|5.574|
|PointGap|Numerical optimization|26.49|1,452.711|1/1|100.0%|16.336|14.374|1,437.373|13.001|0|0|0|0.410|0.120|1.808|
|TopoAVP|Sampling and search|27.23|1,461.269|1/1|100.0%|85.084|14.435|1,443.531|14.077|0|0|0|1.457|0.217|1.987|
|TriangleArea|Numerical optimization|31.51|1,510.356|1/1|100.0%|18.443|11.977|1,197.733|28.360|0|0|0|21.799|45.071|217.393|
|CubicSDO|Numerical optimization|40.63|1,615.066|1/1|100.0%|19.927|15.732|1,573.238|20.322|0|0|0|1.202|1.478|18.826|
|FanMSDF|Numerical optimization|51.40|1,738.750|1/1|100.0%|14.879|16.907|1,690.694|24.305|0|0|0|2.479|0.424|20.849|
|HullLocal|Numerical optimization|52.32|1,749.327|1/1|100.0%|26.574|17.358|1,735.813|11.077|0|0|0|0.517|0.146|1.775|
|SuGlobal|Numerical optimization|60.89|1,847.736|1/1|100.0%|17.375|16.681|1,668.050|21.088|0|0|0|16.961|3.466|138.171|
|BOMP|Numerical optimization|62.83|1,870.118|1/1|100.0%|56.048|17.995|1,799.479|13.149|0|0|0|0.252|0.019|57.219|
|SigPark|Numerical optimization|63.10|1,873.218|1/1|100.0%|15.955|16.524|1,652.400|19.075|0|0|0|15.370|22.995|163.379|
|DFTPAV_Path|Numerical optimization|71.29|1,967.258|1/1|100.0%|19.597|19.326|1,932.590|25.195|0|0|0|0.139|0.405|8.928|
|CaoNeighbor|Numerical optimization|100.39|2,301.469|1/1|100.0%|15.577|20.922|2,092.218|17.789|0|0|0|16.087|13.638|161.737|
|FuzzyGoal|Numerical optimization|102.19|2,322.161|1/1|100.0%|59.353|21.674|2,167.397|12.281|0|0|0|21.869|23.031|97.583|
|LIOM|Numerical optimization|105.68|2,362.227|1/1|100.0%|51.936|21.453|2,145.318|29.733|0|0|0|43.877|3.803|139.496|
|TDR_OBCA|Numerical optimization|112.31|2,438.397|1/1|100.0%|40.284|20.450|2,045.021|29.609|0|0|0|27.299|69.849|266.620|
|GuoStrategy|Sampling and search|114.40|2,462.370|1/1|100.0%|0.327|24.270|2,426.966|31.739|0|0|0|0.243|0.003|3.419|
|WadaPPR|Geometric|117.22|2,494.748|1/1|100.0%|0.433|24.149|2,414.893|25.700|0|0|0|4.486|1.531|48.138|
|IPDDP|Numerical optimization|130.78|2,650.423|1/1|100.0%|14.118|24.408|2,440.784|16.465|0|0|0|26.177|4.173|162.824|
|GHATarget|Sampling and search|131.26|2,656.022|1/1|100.0%|2.280|24.636|2,463.570|17.688|0|0|0|15.307|9.393|150.064|
|DPGrid|Sampling and search|132.54|2,670.691|1/1|100.0%|27.640|25.787|2,578.735|26.356|0|0|0|0.629|0.202|64.769|
|AntiY|Sampling and search|146.95|2,836.190|1/1|100.0%|0.510|20.308|2,030.776|35.991|0|0|0|0.989|0.489|767.946|
|SLiFS|Numerical optimization|149.38|2,864.114|1/1|100.0%|17.482|26.663|2,666.262|16.782|0|0|0|30.699|10.905|139.467|
|BetaPark|Geometric|159.71|2,982.772|1/1|100.0%|12.148|29.355|2,935.509|30.678|0|0|0|9.135|3.893|3.556|
|SlotLoop|Knowledge-based|160.16|2,987.898|1/1|100.0%|0.307|17.010|1,700.968|29.106|0|0|0|16.985|6.625|1,234.213|
|TEB|Sampling and search|184.12|3,263.039|30/30|100.0%|38.343|32.147|3,214.719|31.377|0|0|0|5.549|1.083|10.311|
|HA&#42;+CG|Sampling and search|186.19|3,286.874|1/1|100.0%|12.307|32.416|3,241.630|32.313|0|0|0|4.891|0.966|7.074|
|BiRRT_HC|Geometric|186.23|3,287.299|30/30|100.0%|0.035|32.114|3,211.355|52.699|0|0|0|1.050|0.434|21.761|
|DirectMap|Sampling and search|201.69|3,464.866|1/1|100.0%|2.412|13.564|1,356.397|22.821|0|0|0|438.561|517.142|1,129.946|
|BackCC|Sampling and search|204.02|3,491.656|1/1|100.0%|12.155|34.378|3,437.804|49.999|0|0|0|1.116|0.051|2.687|
|KinoDeform|Numerical optimization|250.45|4,024.910|27/30|90.0%|10.101|39.606|3,960.560|62.818|0|0|0|0.836|0.141|0.554|
|RegionInit|Numerical optimization|268.93|4,237.051|1/1|100.0%|43.020|33.338|3,333.755|64.784|0|0|0|69.233|71.725|697.554|
|DL_IAPS_PJSO|Numerical optimization|275.81|4,316.162|1/1|100.0%|28.524|42.871|4,287.133|20.463|0|0|0|3.892|2.063|2.611|
|BiRRT_HCR|Geometric|285.20|4,424.004|30/30|100.0%|0.120|43.522|4,352.170|56.716|0|0|0|2.972|0.076|12.070|
|ArtRef|Numerical optimization|290.43|4,484.007|1/1|100.0%|21.194|42.847|4,284.713|22.784|0|0|0|112.123|32.617|31.770|
|GearQP|Sampling and search|316.78|4,786.598|1/1|100.0%|14.919|43.447|4,344.661|20.753|0|0|0|52.722|70.267|298.196|
|CC_PRM|Geometric|331.67|4,957.620|30/30|100.0%|1.079|48.872|4,887.169|61.211|0|0|0|2.006|0.257|6.977|
|RITP|Numerical optimization|357.84|5,258.174|1/1|100.0%|12.191|52.288|5,228.842|24.799|0|0|0|1.020|3.292|0.220|
|LianEHA|Sampling and search|484.25|6,710.059|1/1|100.0%|18.115|59.688|5,968.761|58.885|0|0|0|117.252|57.517|507.644|
|CPRM|Sampling and search|538.80|7,336.552|28/30|93.3%|7.117|70.841|7,084.087|76.683|0|0|0|32.968|42.951|99.862|
|StateRoadmap|Sampling and search|653.05|8,648.684|1/1|100.0%|3.695|14.710|1,470.979|22.986|0|0|0|701.371|566.576|5,886.771|
|LamirauxSmooth|Geometric|1,093.28|13,704.586|30/30|100.0%|14.333|134.084|13,408.446|265.008|0|0|0|2.659|2.244|26.228|
|PrAC|Sampling and search|1,355.12|16,711.749|1/1|100.0%|0.081|22.703|2,270.311|38.290|0|0|0|959.285|916.911|12,526.952|
|RRTStarConnect|Sampling and search|1,544.33|18,884.838|30/30|100.0%|0.221|22.304|2,230.449|36.712|0|15|0|552.912|894.215|15,170.551|
|Sinusoid_RTR|Geometric|1,753.60|21,288.240|3/30|10.0%|5.566|206.765|20,676.465|476.150|0|0|0|1.427|1.336|132.862|
|SmoothBiRRT|Sampling and search|1,929.57|23,309.285|15/30|50.0%|71.390|22.984|2,298.387|37.126|0|6|0|421.016|718.052|19,834.705|
|IMPlanner|Sampling and search|2,023.91|24,392.765|1/1|100.0%|0.708|24.627|2,462.742|43.926|0|0|0|964.308|2,349.067|18,572.721|
|NeuralFieldParking|Simulation-based|2,202.68|26,445.907|1/1|100.0%|5.270|21.965|2,196.453|37.247|0|0|0|1,191.463|2,393.066|20,627.678|
|HJBA|Sampling and search|2,483.54|29,671.457|30/30|100.0%|54.252|18.519|1,851.917|28.316|0|17|0|617.782|1,130.921|26,042.521|
|HOPE|Learning-based|5,938.54|69,351.526|30/30|100.0%|7.328|296.411|29,641.105|656.595|0|11|0|1,288.390|1,833.817|35,931.618|
|RTR_TTS|Geometric|6,162.00|71,917.949|19/30|63.3%|8.927|711.283|71,128.283|742.017|0|0|0|1.438|0.226|45.985|
|BicchiTangents|Sampling and search|—|—|1/1|100.0%|0.212|—|—|—|0|1|0|—|—|—|
|SCPSM|Sampling and search|—|—|1/1|100.0%|0.685|—|—|—|0|1|0|—|—|—|
|BIAGT|Sampling and search|—|—|1/1|100.0%|3.208|—|—|—|0|1|0|—|—|—|
|WGRRT|Sampling and search|—|—|30/30|100.0%|4.167|—|—|—|0|30|0|—|—|—|
|LaumondRS|Geometric|—|—|30/30|100.0%|12.232|—|—|—|0|30|0|—|—|—|
|OSEHS|Sampling and search|—|—|1/1|100.0%|15.006|—|—|—|0|1|0|—|—|—|
|PointPotentialOCP|Numerical optimization|—|—|1/1|100.0%|15.359|—|—|—|0|1|0|—|—|—|
|BL_Dijkstra|Sampling and search|—|—|1/1|100.0%|29.621|—|—|—|0|1|0|—|—|—|
|TPCKC|Numerical optimization|—|—|1/1|100.0%|33.836|—|—|—|0|1|0|—|—|—|
|Eta3|Numerical optimization|—|—|1/1|100.0%|37.138|—|—|—|0|1|0|—|—|—|
|GuidanceRules|Knowledge-based|—|—|0/1|0.0%|0.002|—|—|—|0|—|—|—|—|—|
|FeedbackParking|Simulation-based|—|—|0/1|0.0%|9.177|—|—|—|0|—|—|—|—|—|
|JuniorCG|Sampling and search|—|—|0/1|0.0%|12.386|—|—|—|0|—|—|—|—|—|
|STC|Numerical optimization|—|—|0/1|0.0%|17.451|—|—|—|0|—|—|—|—|—|
|GraphBellman|Sampling and search|—|—|0/1|0.0%|19.430|—|—|—|0|—|—|—|—|—|
|HuaTunnel|Numerical optimization|—|—|0/1|0.0%|27.142|—|—|—|0|—|—|—|—|—|

[Case data](cases/Case12.mat) · [Plot data](figures/data/HA_CG_12_01.npz) · [Cost key](#cost-of-a-contact-free-execution) · [Overall results](#overall-results) · [All scenes](#parking-scenes)

## Overall results

**5,649 of 6,096 calls passed the open-loop checks.** Among those accepted plans, **4,742** ran without contact. Every admitted execution ran through its final stop. [Starting states](results/initial_states.json) · [Submitted poses](results/input_checks.json) · [Gear changes and stops](results/direction_audit.json)

Read **[Loss %](scoring/README.md#ranking-and-coverage)** alongside **Success**, **Cases** and **Clear**. Each case contributes the mean over its contact-free executions. These case means receive equal weight. Each loss uses the reference for that case. A low loss based on a few tasks can rank ahead of a result covering all twelve.

| Column | Meaning |
|---|---|
| Solved · Success | Accepted plans over all calls and the corresponding percentage. The 58 deterministic planners have 12 calls each. The 15 randomized planners have 360 each. |
| Cases | Number of tasks with at least one scored execution, out of 12. |
| Clear · Stalled | Contact-free executions over accepted plans, and the number stopped early by the watchdog. A stalled execution can be contact-free. |
| Plan s · Execution s | Mean planning wall time over every call, and mean simulated time to rest over cases with a score, both in seconds. |
| Mean cost · Loss % | Mean execution cost J and mean percentage loss relative to each case reference. Lower is better for both. The table is sorted by loss. |

**Survey** · ○ marks the 47 implementations whose sources include a study in the survey's 167. × marks the 26 with sources only in the wider collection of 805. Planner names link to the code.


|Planner|Family|Survey|Loss %|Mean cost|Solved|Success|Cases|Clear|Stalled|Plan s|Execution s|
|---|---|:---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|[IndirectOCP](planners/IndirectOCP)|Numerical optimization|○|**0.71**|1,071.771|9/12|75.0%|9/12|9/9|0|23.055|10.470|
|[HyperplaneOCP](planners/HyperplaneOCP)|Numerical optimization|×|2.51|1,107.112|10/12|83.3%|10/12|10/10|0|40.970|10.346|
|[SE2_NMPC](planners/SE2_NMPC)|Numerical optimization|○|3.86|1,137.036|9/12|75.0%|9/12|9/9|0|49.205|10.468|
|[PointPotentialOCP](planners/PointPotentialOCP)|Numerical optimization|○|5.73|1,000.787|9/12|75.0%|3/12|3/9|0|29.486|9.053|
|[H_OBCA](planners/H_OBCA)|Numerical optimization|○|17.88|1,177.448|12/12|100.0%|7/12|7/12|0|14.589|11.600|
|[AnytimePSRO](planners/AnytimePSRO)|Numerical optimization|×|24.15|1,359.085|12/12|100.0%|11/12|11/12|0|12.515|11.753|
|[ReducedSeed](planners/ReducedSeed)|Numerical optimization|×|27.07|1,389.232|12/12|100.0%|11/12|11/12|0|8.117|11.677|
|[TriangleArea](planners/TriangleArea)|Numerical optimization|○|31.82|1,448.762|12/12|100.0%|11/12|11/12|0|14.300|11.638|
|[PointGap](planners/PointGap)|Numerical optimization|○|32.77|1,455.340|12/12|100.0%|11/12|11/12|0|14.647|14.366|
|[Eta3](planners/Eta3)|Numerical optimization|×|38.45|1,446.574|10/12|83.3%|8/12|8/10|0|40.858|14.175|
|[TPCKC](planners/TPCKC)|Numerical optimization|○|43.37|1,556.877|10/12|83.3%|7/12|7/10|0|50.864|10.215|
|[CubicSDO](planners/CubicSDO)|Numerical optimization|○|44.07|1,646.960|12/12|100.0%|12/12|12/12|0|9.906|15.983|
|[VPF](planners/VPF)|Numerical optimization|○|44.99|1,638.799|12/12|100.0%|12/12|12/12|0|24.422|15.667|
|[SobolJoint](planners/SobolJoint)|Sampling and search|×|45.43|1,637.130|11/12|91.7%|11/12|11/11|0|6.055|16.106|
|[BOMP](planners/BOMP)|Numerical optimization|○|46.20|1,620.803|12/12|100.0%|8/12|8/12|0|27.735|15.549|
|[FanMSDF](planners/FanMSDF)|Numerical optimization|○|48.16|1,687.712|12/12|100.0%|12/12|12/12|0|13.542|16.391|
|[HullLocal](planners/HullLocal)|Numerical optimization|○|48.34|1,662.056|12/12|100.0%|12/12|12/12|0|29.658|16.468|
|[SuGlobal](planners/SuGlobal)|Numerical optimization|○|52.25|1,656.626|12/12|100.0%|11/12|11/12|0|10.638|15.293|
|[SigPark](planners/SigPark)|Numerical optimization|×|57.06|1,797.609|12/12|100.0%|12/12|12/12|0|9.557|16.475|
|[TopoAVP](planners/TopoAVP)|Sampling and search|×|63.51|1,867.543|12/12|100.0%|11/12|11/12|0|24.411|18.378|
|[RegionInit](planners/RegionInit)|Numerical optimization|×|69.06|1,852.475|12/12|100.0%|11/12|11/12|0|28.087|15.009|
|[STC](planners/STC)|Numerical optimization|×|73.38|2,093.756|7/12|58.3%|7/12|7/7|0|14.818|17.283|
|[JuniorCG](planners/JuniorCG)|Sampling and search|×|76.62|2,009.948|11/12|91.7%|11/12|11/11|0|7.077|19.732|
|[DFTPAV_Path](planners/DFTPAV_Path)|Numerical optimization|○|84.47|2,067.175|6/12|50.0%|6/12|6/6|0|14.918|20.285|
|[GuoStrategy](planners/GuoStrategy)|Sampling and search|○|94.38|2,194.936|11/12|91.7%|11/12|11/11|0|1.867|21.605|
|[CaoNeighbor](planners/CaoNeighbor)|Numerical optimization|○|100.71|2,293.152|12/12|100.0%|12/12|12/12|0|8.928|21.559|
|[FuzzyGoal](planners/FuzzyGoal)|Numerical optimization|×|102.28|2,178.483|12/12|100.0%|11/12|11/12|0|35.352|20.660|
|[WadaPPR](planners/WadaPPR)|Geometric|○|104.44|2,265.493|11/12|91.7%|11/12|11/11|0|1.515|22.042|
|[GHATarget](planners/GHATarget)|Sampling and search|×|107.33|2,287.252|12/12|100.0%|12/12|12/12|0|1.856|20.648|
|[TDR_OBCA](planners/TDR_OBCA)|Numerical optimization|○|108.76|2,207.864|11/12|91.7%|8/12|8/11|0|28.586|18.716|
|[BetaPark](planners/BetaPark)|Geometric|○|125.47|2,572.944|12/12|100.0%|12/12|12/12|0|6.382|25.325|
|[TEB](planners/TEB)|Sampling and search|○|127.10|2,591.844|360/360|100.0%|12/12|360/360|0|32.389|25.518|
|[IPDDP](planners/IPDDP)|Numerical optimization|○|130.68|2,511.485|11/12|91.7%|11/12|11/11|0|8.643|23.678|
|[HA&#42;+CG](planners/HA_CG)|Sampling and search|○|131.54|2,641.660|12/12|100.0%|12/12|12/12|0|6.638|25.901|
|[DPGrid](planners/DPGrid)|Sampling and search|×|134.24|2,552.924|11/12|91.7%|11/12|11/11|0|30.160|23.820|
|[BackCC](planners/BackCC)|Sampling and search|○|146.21|2,856.408|12/12|100.0%|12/12|12/12|0|6.385|28.162|
|[SLiFS](planners/SLiFS)|Numerical optimization|×|149.15|2,761.143|12/12|100.0%|12/12|12/12|0|22.040|25.947|
|[GearQP](planners/GearQP)|Sampling and search|○|167.79|3,139.482|12/12|100.0%|12/12|12/12|0|7.175|29.176|
|[HuaTunnel](planners/HuaTunnel)|Numerical optimization|×|181.87|3,304.241|10/12|83.3%|10/12|10/10|0|16.803|30.738|
|[KinoDeform](planners/KinoDeform)|Numerical optimization|×|209.21|3,470.170|332/360|92.2%|12/12|332/332|0|7.546|34.156|
|[BiRRT_HC](planners/BiRRT_HC)|Geometric|○|216.28|3,572.272|359/360|99.7%|12/12|358/359|0|0.496|34.951|
|[LIOM](planners/LIOM)|Numerical optimization|○|241.45|3,785.168|11/12|91.7%|11/12|11/11|0|37.566|33.994|
|[DirectMap](planners/DirectMap)|Sampling and search|○|247.72|3,805.969|10/12|83.3%|10/12|10/10|0|3.120|17.664|
|[RITP](planners/RITP)|Numerical optimization|○|248.59|4,001.934|12/12|100.0%|12/12|12/12|0|6.422|39.782|
|[DL_IAPS_PJSO](planners/DL_IAPS_PJSO)|Numerical optimization|○|267.90|4,176.416|12/12|100.0%|12/12|12/12|0|12.876|41.508|
|[CC_PRM](planners/CC_PRM)|Geometric|○|293.38|4,473.744|360/360|100.0%|12/12|360/360|0|1.522|44.053|
|[ArtRef](planners/ArtRef)|Numerical optimization|○|294.48|4,488.815|12/12|100.0%|12/12|12/12|0|12.945|43.248|
|[BicchiTangents](planners/BicchiTangents)|Sampling and search|×|299.44|4,308.947|10/12|83.3%|8/12|8/10|0|0.191|14.221|
|[LianEHA](planners/LianEHA)|Sampling and search|×|302.00|4,454.501|12/12|100.0%|12/12|12/12|0|17.050|39.072|
|[BiRRT_HCR](planners/BiRRT_HCR)|Geometric|×|332.79|4,849.799|340/360|94.4%|12/12|340/340|0|6.910|47.717|
|[GraphBellman](planners/GraphBellman)|Sampling and search|×|360.76|4,901.138|1/12|8.3%|1/12|1/1|0|24.121|15.014|
|[CPRM](planners/CPRM)|Sampling and search|○|379.02|5,452.380|347/360|96.4%|12/12|345/347|0|12.575|50.685|
|[SlotLoop](planners/SlotLoop)|Knowledge-based|×|395.55|5,917.814|12/12|100.0%|12/12|12/12|0|0.712|19.176|
|[FeedbackParking](planners/FeedbackParking)|Simulation-based|○|409.40|5,542.109|4/12|33.3%|4/12|4/4|0|5.923|54.222|
|[StateRoadmap](planners/StateRoadmap)|Sampling and search|○|414.73|5,861.109|11/12|91.7%|11/12|11/11|0|3.859|16.785|
|[GuidanceRules](planners/GuidanceRules)|Knowledge-based|○|442.83|5,658.104|1/12|8.3%|1/12|1/1|0|0.030|12.415|
|[OSEHS](planners/OSEHS)|Sampling and search|○|679.56|9,169.997|9/12|75.0%|4/12|4/9|0|30.419|17.875|
|[PrAC](planners/PrAC)|Sampling and search|○|695.57|8,985.448|11/12|91.7%|11/12|11/11|0|0.144|23.948|
|[Sinusoid_RTR](planners/Sinusoid_RTR)|Geometric|○|813.28|10,588.853|199/360|55.3%|12/12|199/199|0|3.098|102.941|
|[IMPlanner](planners/IMPlanner)|Sampling and search|○|834.80|10,699.493|12/12|100.0%|12/12|12/12|0|0.780|22.022|
|[SCPSM](planners/SCPSM)|Sampling and search|×|852.48|11,806.820|12/12|100.0%|10/12|10/12|0|1.481|28.943|
|[BIAGT](planners/BIAGT)|Sampling and search|×|965.24|11,298.923|11/12|91.7%|4/12|4/11|0|10.089|20.571|
|[BL_Dijkstra](planners/BL_Dijkstra)|Sampling and search|○|969.71|10,906.477|11/12|91.7%|3/12|3/11|0|19.822|16.092|
|[LamirauxSmooth](planners/LamirauxSmooth)|Geometric|○|1,106.01|14,857.915|360/360|100.0%|12/12|360/360|0|13.570|143.418|
|[AntiY](planners/AntiY)|Sampling and search|×|1,144.17|13,697.638|11/12|91.7%|11/12|11/11|0|0.506|19.301|
|[RTR_TTS](planners/RTR_TTS)|Geometric|×|1,153.60|14,738.692|326/360|90.6%|12/12|326/326|0|1.978|145.679|
|[HJBA](planners/HJBA)|Sampling and search|○|1,299.71|14,843.875|360/360|100.0%|11/12|204/360|0|52.472|19.987|
|[RRTStarConnect](planners/RRTStarConnect)|Sampling and search|○|1,712.36|20,983.812|360/360|100.0%|12/12|231/360|0|0.359|25.130|
|[HOPE](planners/HOPE)|Learning-based|○|2,041.63|25,998.102|349/360|96.9%|12/12|262/349|0|5.530|117.062|
|[SmoothBiRRT](planners/SmoothBiRRT)|Sampling and search|×|2,496.09|27,968.580|265/360|73.6%|11/12|185/265|0|40.286|28.289|
|[LaumondRS](planners/LaumondRS)|Geometric|○|2,532.52|29,389.316|360/360|100.0%|8/12|211/360|0|6.409|15.447|
|[WGRRT](planners/WGRRT)|Sampling and search|○|5,272.22|68,164.583|354/360|98.3%|11/12|109/354|0|2.447|41.464|
|[NeuralFieldParking](planners/NeuralFieldParking)|Simulation-based|○|6,304.19|69,853.846|12/12|100.0%|9/12|9/12|0|6.633|19.737|

[Back to scenes](#parking-scenes) · [Case tables](#results-by-case) · [Evaluator](#evaluator)

## Methods and publications

**Scope of the implementations.** The 30 additions are deterministic adaptations evaluated with one fixed configuration per method across all twelve tasks. Their parameters were tuned on these maps. Inclusion in this extension required at least ten admitted plans and ten contact-free executions in twelve attempts. All twelve results are reported, including rejections and contacts. These figures describe performance on the development tasks. Some implementations isolate a planning stage from a larger system. The [adaptations](#implementation-adaptations) identify the stage and any substituted inputs.

Each row identifies the motion-generation mechanism and links to the source by DOI. The family follows the main contribution of the paper. A method can use a numerical refinement step while belonging to another family. For example, HA&#42;+CG uses search to find a route and optimization to refine it. The [mesh list](scoring/mesh_methods.json) separately identifies all 40 implementations evaluated at 400 optimization configurations.

[Geometric](#geometric) · [Sampling and search](#sampling-and-search) · [Numerical optimization](#numerical-optimization) · [Knowledge-based](#knowledge-based) · [Simulation-based](#simulation-based) · [Learning-based](#learning-based)

### Geometric

|Planner|Survey|Mechanism|Publication|
|---|:---:|---|---|
|[BetaPark](planners/BetaPark)|○|Cubic beta splines join the arcs of a parking maneuver with continuous curvature.|[Fernando Gómez-Bravo et al., “Continuous curvature path generation based on β-spline curves for parking manoeuvres,” Robotics and Autonomous Systems, 2008.](https://doi.org/10.1016/j.robot.2007.08.004)|
|[BiRRT_HC](planners/BiRRT_HC)|○|Bidirectional RRT\* connects poses with hybrid-curvature steering that permits curvature jumps at gear changes.|[Holger Banzhaf et al., “Hybrid curvature steer: A novel extend function for sampling-based nonholonomic motion planning in tight environments,” IEEE International Conference on Intelligent Transportation Systems, 2017.](https://doi.org/10.1109/ITSC.2017.8317757)|
|[BiRRT_HCR](planners/BiRRT_HCR)|×|Bidirectional RRT\* uses steering curves that preserve curvature and its rate of change within each driving direction.|[Holger Banzhaf et al., “From G2 to G3 continuity: Continuous curvature rate steering functions for sampling-based nonholonomic motion planning,” IEEE Intelligent Vehicles Symposium, 2018.](https://doi.org/10.1109/IVS.2018.8500653)|
|[CC_PRM](planners/CC_PRM)|○|A directed probabilistic roadmap links sampled poses with continuous-curvature steering curves.|[Thierry Fraichard and Alexis Scheuer, “From Reeds and Shepp's to continuous-curvature paths,” IEEE Transactions on Robotics, 2004.](https://doi.org/10.1109/TRO.2004.833789)|
|[LamirauxSmooth](planners/LamirauxSmooth)|○|Canonical curves preserve continuous steering along the shared guide and allow random shortcuts when time permits.|[Florent Lamiraux and Jean-Paul Laumond, “Smooth motion planning for car-like vehicles,” IEEE Transactions on Robotics and Automation, 2001.](https://doi.org/10.1109/70.954762)|
|[LaumondRS](planners/LaumondRS)|○|Recursive subdivision fits Reeds–Shepp connections to the shared geometric guide before an optional random shortening step.|[Jean-Paul Laumond et al., “A motion planner for nonholonomic mobile robots,” IEEE Transactions on Robotics and Automation, 1994.](https://doi.org/10.1109/70.326564)|
|[RTR_TTS](planners/RTR_TTS)|×|Rotation and translation trees find a geometric route that local steering curves approximate with continuous curvature.|[Domokos Kiss and Gábor Tevesz, “Autonomous path planning for road vehicles in narrow environments: An efficient continuous curvature approach,” Journal of Advanced Transportation, 2017.](https://doi.org/10.1155/2017/2521638)|
|[Sinusoid_RTR](planners/Sinusoid_RTR)|○|An RTR obstacle planner supplies intermediate poses that a three-stage sinusoidal steering law connects recursively.|[Steering law — Richard M. Murray and S. Shankar Sastry, “Steering nonholonomic systems using sinusoids,” IEEE Conference on Decision and Control, 1990.](https://doi.org/10.1109/CDC.1990.203994)<br><br>[RTR adapter — Domokos Kiss and Gábor Tevesz, “Autonomous path planning for road vehicles in narrow environments: An efficient continuous curvature approach,” Journal of Advanced Transportation, 2017.](https://doi.org/10.1155/2017/2521638)|
|[WadaPPR](planners/WadaPPR)|○|A feasible parking region identifies straight and circular entry maneuvers and additional reversals.|[Massaki Wada et al., “Development of advanced parking assistance system,” IEEE Transactions on Industrial Electronics, 2003.](https://doi.org/10.1109/TIE.2002.807690)|

### Sampling and search

|Planner|Survey|Mechanism|Publication|
|---|:---:|---|---|
|[AntiY](planners/AntiY)|×|Bidirectional search discourages short alternating maneuvers that form a Y-shaped path.|[Liguo Zang et al., “An Anti-Y-shaped efficient parking path planning method for restricted areas,” Robotics and Autonomous Systems, 2026.](https://doi.org/10.1016/j.robot.2026.105618)|
|[BackCC](planners/BackCC)|○|A backward matching procedure constructs continuous-curvature connections along a discrete route.|[Bernhard Müller et al., “Continuous curvature trajectory design and feedforward control for parking a car,” IEEE Transactions on Control Systems Technology, 2007.](https://doi.org/10.1109/TCST.2006.890289)|
|[BIAGT](planners/BIAGT)|×|Two guided trees expand steering and gear choices from the start and goal to construct the static parking path.|[Yebin Wang, Emma Hansen, and Heejin Ahn, “Hierarchical planning for autonomous parking in dynamic environments,” IEEE Transactions on Control Systems Technology, 2024.](https://doi.org/10.1109/TCST.2024.3367468)|
|[BicchiTangents](planners/BicchiTangents)|×|A graph of obstacle-supported circular arcs and common tangents yields a bounded-curvature path.|[Antonio Bicchi, Giuseppe Casalino, and Corrado Santilli, “Planning shortest bounded-curvature paths for a class of nonholonomic vehicles among obstacles,” IEEE International Conference on Robotics and Automation, 1995.](https://doi.org/10.1109/ROBOT.1995.525466)|
|[BL_Dijkstra](planners/BL_Dijkstra)|○|A direction-indexed search propagates six controls, minimizing reversals and breaking ties by path length.|[Jérôme Barraquand and Jean-Claude Latombe, “Nonholonomic multibody mobile robots: Controllability and motion planning in the presence of obstacles,” Algorithmica, 1993.](https://doi.org/10.1007/BF01891837)|
|[CPRM](planners/CPRM)|○|A two-level roadmap is customized to the turning radius, checked lazily along candidate routes and smoothed with cubic B-splines when feasible.|[Guang Song and Nancy M. Amato, “Randomized motion planning for car-like robots with C-PRM,” IEEE/RSJ International Conference on Intelligent Robots and Systems, 2001.](https://doi.org/10.1109/IROS.2001.973333)|
|[DirectMap](planners/DirectMap)|○|Forward and backward control maps supply candidate connections for local control refinement.|[Wei Liu et al., “Parking Like a Human: A Direct Trajectory Planning Solution,” IEEE Transactions on Intelligent Transportation Systems, 2017.](https://doi.org/10.1109/TITS.2017.2687047)|
|[DPGrid](planners/DPGrid)|×|Backward dynamic programming propagates maneuver costs over a pose grid refined near the goal.|[Georg Schildbach and Francesco Borrelli, “A dynamic programming approach for nonholonomic vehicle maneuvering in tight environments,” IEEE Intelligent Vehicles Symposium, 2016.](https://doi.org/10.1109/IVS.2016.7535379)|
|[GearQP](planners/GearQP)|○|A spatial quadratic program assigns squared speeds before gear-constrained trajectory optimization.|[Yiming Li et al., “Parking Trajectory Planning for Autonomous Mining Trucks: A Global Optimal Method Based on Divide-and-Conquer Strategy,” IEEE Transactions on Vehicular Technology, 2026.](https://doi.org/10.1109/TVT.2025.3604481)|
|[GHATarget](planners/GHATarget)|×|A search from the target provides candidate direction sequences for conditional trajectory optimization.|[Bai Li et al., “Mixed-Integer and Conditional Trajectory Planning for an Autonomous Mining Truck in Loading/Dumping Scenarios: A Global Optimization Approach,” IEEE Transactions on Intelligent Vehicles, 2023.](https://doi.org/10.1109/TIV.2022.3214777)|
|[GraphBellman](planners/GraphBellman)|×|A graph solver interpolates the Bellman value function over finite elements for forward and reverse driving modes.|[Mattia Laurini, Luca Consolini, and Marco Locatelli, “A graph-based algorithm for optimal control of switched systems: An application to car parking,” IEEE Transactions on Automatic Control, 2021.](https://doi.org/10.1109/TAC.2021.3060706)|
|[GuoStrategy](planners/GuoStrategy)|○|The planner tests direct entry, adjustment, repeated reversals and detours in order.|[Dong Guo et al., “An automatic parking decision framework based on interactive perception prediction and multiple strategy planning,” Robotics and Autonomous Systems, 2026.](https://doi.org/10.1016/j.robot.2026.105520)|
|[HA&#42;+CG](planners/HA_CG)|○|A hybrid A\* search connects continuous vehicle poses, then conjugate-gradient optimization smooths the path.|[Dmitri Dolgov et al., “Path planning for autonomous vehicles in unknown semi-structured environments,” International Journal of Robotics Research, 2010.](https://doi.org/10.1177/0278364909359210)|
|[HJBA](planners/HJBA)|○|Hamilton–Jacobi reachability identifies safe intermediate states for bidirectional A\* search.|[Xuemin Chi et al., “Fast path planning for autonomous vehicle parking with safety-guarantee using Hamilton-Jacobi reachability,” IEEE Transactions on Vehicular Technology, 2026.](https://doi.org/10.1109/TVT.2026.3677282)|
|[IMPlanner](planners/IMPlanner)|○|A tiled distance field supports bidirectional search with variable step sizes.|[Weihuang Chen et al., “IM Planner: Efficient Path Planner Based on Incremental Patch Map in Unknown Environment,” IEEE Transactions on Instrumentation and Measurement, 2025.](https://doi.org/10.1109/TIM.2025.3547534)|
|[JuniorCG](planners/JuniorCG)|×|The free-space planner refines steering controls by conjugate gradients.|[Michael Montemerlo et al., “Junior: The Stanford entry in the urban challenge,” Journal of Field Robotics, 2008.](https://doi.org/10.1002/rob.20258)|
|[LianEHA](planners/LianEHA)|×|A grid corridor distinguishes wide and narrow regions for subsequent planning and optimization.|[Jing Lian et al., “Trajectory Planning for Autonomous Valet Parking in Narrow Environments With Enhanced Hybrid A∗ Search and Nonlinear Optimization,” IEEE Transactions on Intelligent Vehicles, 2023.](https://doi.org/10.1109/TIV.2023.3268088)|
|[OSEHS](planners/OSEHS)|○|An orientation-aware chain of free-space circles guides a heuristic search over forward and reverse motions.|[Chao Chen, Markus Rickert, and Alois Knoll, “Path planning with orientation-aware space exploration guided heuristic search for autonomous parking and maneuvering,” IEEE Intelligent Vehicles Symposium, 2015.](https://doi.org/10.1109/IVS.2015.7225838)|
|[PrAC](planners/PrAC)|○|A motion-primitive lattice supports bidirectional search and graph smoothing.|[Alexander Botros and Stephen L. Smith, “Spatio-Temporal Lattice Planning Using Optimal Motion Primitives,” IEEE Transactions on Intelligent Transportation Systems, 2023.](https://doi.org/10.1109/TITS.2023.3297068)|
|[RRTStarConnect](planners/RRTStarConnect)|○|Two sampling trees use RRT\* rewiring and Reeds–Shepp connections to improve the path between the start and goal.|[Sebastian Klemm et al., “RRT\*-Connect: Faster, asymptotically optimal motion planning,” IEEE International Conference on Robotics and Biomimetics, 2015.](https://doi.org/10.1109/ROBIO.2015.7419012)|
|[SCPSM](planners/SCPSM)|×|A safety corridor constrains the search for an approach and a final parking maneuver.|[Kai Liu et al., “Automated Parking Planning Based on Safety Corridor Constraints and Parking Space Matching,” IEEE Transactions on Intelligent Transportation Systems, 2026.](https://doi.org/10.1109/TITS.2026.3715511)|
|[SmoothBiRRT](planners/SmoothBiRRT)|×|A third tree smooths paths from bidirectional RRT\* and feeds improved nodes back into the search.|[Jyun-Hao Jhang, Feng-Li Lian, and Yu-Hsiang Hao, “Forward and backward motion planning for autonomous parking using smooth-feedback bidirectional rapidly-exploring random trees\* with pattern cost penalty,” IEEE International Conference on Automation Science and Engineering, 2020.](https://doi.org/10.1109/CASE48305.2020.9216968)|
|[SobolJoint](planners/SobolJoint)|×|A Sobol sequence guides a rewiring tree search followed by trajectory optimization.|[Jiulong Yang et al., “Sobol sequence RRT\* and numerical optimal joint algorithm-based automatic parking trajectory planning of four-wheel steering vehicles,” Robotics and Autonomous Systems, 2025.](https://doi.org/10.1016/j.robot.2024.104909)|
|[StateRoadmap](planners/StateRoadmap)|○|A multiresolution roadmap connects guide intervals with paired arcs or clothoids.|[Yuichi Tazaki et al., “Parking Trajectory Planning Using Multiresolution State Roadmaps,” IEEE Transactions on Intelligent Vehicles, 2017.](https://doi.org/10.1109/TIV.2017.2769882)|
|[TEB](planners/TEB)|○|The planner explores distinct route topologies and optimizes vehicle states and time intervals along each elastic band.|[Christoph Rösmann, Frank Hoffmann, and Torsten Bertram, “Integrated online trajectory planning and optimization in distinctive topologies,” Robotics and Autonomous Systems, 2017.](https://doi.org/10.1016/j.robot.2016.11.007)|
|[TopoAVP](planners/TopoAVP)|×|A multiscale skeleton guides separate searches for the approach, main route and entry.|[Kai Liu et al., “Efficient Topology-Aware Motion Planning for AVP in Large-Scale Occupancy Map,” IEEE Transactions on Intelligent Transportation Systems, 2026.](https://doi.org/10.1109/TITS.2025.3628926)|
|[WGRRT](planners/WGRRT)|○|Geometric waypoints guide a bidirectional kinematic tree search, followed by graph pruning, value iteration and path shortening.|[Yebin Wang, Devesh K. Jha, and Yukiyasu Akemi, “A two-stage RRT path planner for automated parking,” IEEE International Conference on Automation Science and Engineering, 2017.](https://doi.org/10.1109/COASE.2017.8256153)|

### Numerical optimization

|Planner|Survey|Mechanism|Publication|
|---|:---:|---|---|
|[AnytimePSRO](planners/AnytimePSRO)|×|It refines trajectories within pose trust regions using triangle-area constraints and retains the lowest-cost candidate found so far.|[Xiaoming Chen et al., “An anytime trajectory optimizer for accurately parking an autonomous vehicle in tiny spaces,” IEEE Transactions on Vehicular Technology, 2025.](https://doi.org/10.1109/TVT.2025.3539446)|
|[ArtRef](planners/ArtRef)|○|An auxiliary reference guides receding-horizon planning without a hard terminal pose constraint.|[Hongjiu Yang et al., “Artificial Reference-Based Terminal-Free NMPC for Autonomous Parking Among Irregularly Placed Vehicles,” IEEE Transactions on Automation Science and Engineering, 2026.](https://doi.org/10.1109/TASE.2026.3680207)|
|[BOMP](planners/BOMP)|○|A pseudospectral optimal control problem uses dual certificates from a lower-level separation problem to enforce obstacle clearance.|[Shenglei Shi et al., “A bilevel optimal motion planning (BOMP) model with application to autonomous parking,” International Journal of Intelligent Robotics and Applications, 2019.](https://doi.org/10.1007/s41315-019-00109-z)|
|[CaoNeighbor](planners/CaoNeighbor)|○|The optimizer queries nearby obstacles and updates its collision constraints as the trajectory changes.|[Yongxing Cao et al., “Optimization-Based Automated Parking Trajectory Planning in Unstructured Environments with Efficient Obstacle Query,” IEEE Transactions on Intelligent Transportation Systems, 2025.](https://doi.org/10.1109/TITS.2025.3605300)|
|[CubicSDO](planners/CubicSDO)|○|Direct collocation optimizes the maneuver and its duration using cubic polynomials.|[Bai Li et al., “Time-Optimal Maneuver Planning in Automatic Parallel Parking Using a Simultaneous Dynamic Optimization Approach,” IEEE Transactions on Intelligent Transportation Systems, 2016.](https://doi.org/10.1109/TITS.2016.2546386)|
|[DFTPAV_Path](planners/DFTPAV_Path)|○|A differential-flatness formulation optimizes quintic segments, durations and gear changes, then exports the geometric path.|[Zhichao Han et al., “An efficient spatial-temporal trajectory planner for autonomous vehicles in unstructured environments,” IEEE Transactions on Intelligent Transportation Systems, 2024.](https://doi.org/10.1109/TITS.2023.3315320)|
|[DL_IAPS_PJSO](planners/DL_IAPS_PJSO)|○|Iterative anchor adjustment smooths the path before a piecewise-jerk optimization assigns speed along it.|[Jinyun Zhou et al., “Autonomous driving trajectory optimization with dual-loop iterative anchoring path smoothing and piecewise-jerk speed optimization,” IEEE Robotics and Automation Letters, 2021.](https://doi.org/10.1109/LRA.2020.3045925)|
|[Eta3](planners/Eta3)|×|The planner optimizes seventh-degree η³-splines for path length, curvature and curvature variation under clearance constraints.|[Gabriele Lini, Aurelio Piazzi, and Luca Consolini, “Multi-optimization of η³-splines for autonomous parking,” IEEE Conference on Decision and Control and European Control Conference, 2011.](https://doi.org/10.1109/CDC.2011.6161095)|
|[FanMSDF](planners/FanMSDF)|○|Vertex-to-edge tests in both directions separate the vehicle and each polygon.|[Jiayu Fan et al., “Exact Obstacle Avoidance for Autonomous Vehicles in Polygonal Domains,” IEEE Transactions on Systems, Man, and Cybernetics: Systems, 2024.](https://doi.org/10.1109/TSMC.2024.3412172)|
|[FuzzyGoal](planners/FuzzyGoal)|×|Fuzzy goal programming balances three objectives through membership functions.|[Gaochang Zhang et al., “Fuzzy Goal Programming Algorithm for Multi-Objective Trajectory Optimal Parking of Autonomous Vehicles,” IEEE Transactions on Intelligent Vehicles, 2024.](https://doi.org/10.1109/TIV.2023.3311536)|
|[H_OBCA](planners/H_OBCA)|○|A hybrid A\* search initializes trajectory optimization with dual constraints enforcing separation between the vehicle and obstacles.|[Parking algorithm — Xiaojing Zhang et al., “Autonomous parking using optimization-based collision avoidance,” IEEE Conference on Decision and Control, 2018.](https://doi.org/10.1109/CDC.2018.8619433)<br><br>[Dual formulation — Xiaojing Zhang, Alexander Liniger, and Francesco Borrelli, “Optimization-based collision avoidance,” IEEE Transactions on Control Systems Technology, 2021.](https://doi.org/10.1109/TCST.2019.2949540)|
|[HuaTunnel](planners/HuaTunnel)|×|Circular tunnels bound the trajectory during exterior-penalty optimization.|[Bikang Hua et al., “A Lightweight Optimal Trajectory Planning for Smart Summon in Highly Complex and Irregular Parking Lot Scenarios,” IEEE Transactions on Intelligent Transportation Systems, 2024.](https://doi.org/10.1109/TITS.2024.3358380)|
|[HullLocal](planners/HullLocal)|○|One separating plane per obstacle protects the convex hull of adjacent vehicle poses.|[Jiayu Fan et al., “Interval-wise Collision Avoidance for Autonomous Vehicles in Polygonal Domains,” IEEE Transactions on Vehicular Technology, 2026.](https://doi.org/10.1109/TVT.2026.3736614)|
|[HyperplaneOCP](planners/HyperplaneOCP)|×|An optimal control problem places separating hyperplanes between the vehicle polygon and each obstacle.|[Jiayu Fan, Nikolce Murgovski, and Jun Liang, “Efficient optimization-based trajectory planning for unmanned systems in confined environments,” IEEE Transactions on Intelligent Transportation Systems, 2024.](https://doi.org/10.1109/TITS.2024.3436045)|
|[IndirectOCP](planners/IndirectOCP)|○|The planner solves a state–costate boundary value problem to balance maneuver duration and obstacle proximity.|[Edoardo Pagot et al., “Fast planning and tracking of complex autonomous parking maneuvers with optimal control and pseudo-neural networks,” IEEE Access, 2023.](https://doi.org/10.1109/ACCESS.2023.3330431)|
|[IPDDP](planners/IPDDP)|○|Primal–dual interior-point differential dynamic programming updates an initially infeasible trajectory.|[Andrei Pavlov et al., “Interior Point Differential Dynamic Programming,” IEEE Transactions on Control Systems Technology, 2021.](https://doi.org/10.1109/TCST.2021.3049416)|
|[KinoDeform](planners/KinoDeform)|×|Two trees explore vehicle states and a variational trajectory deformation connects selected branches.|[Florent Lamiraux, Etienne Ferré, and Erwan Vallée, “Kinodynamic motion planning: Connecting exploration trees using trajectory optimization methods,” IEEE International Conference on Robotics and Automation, 2004.](https://doi.org/10.1109/robot.2004.1308894)|
|[LIOM](planners/LIOM)|○|The optimizer builds safe corridors for vehicle-covering discs and iteratively penalizes residuals in the motion and geometry equations.|[Bai Li et al., “Optimization-based trajectory planning for autonomous parking with irregularly placed obstacles: A lightweight iterative framework,” IEEE Transactions on Intelligent Transportation Systems, 2022.](https://doi.org/10.1109/TITS.2021.3109011)|
|[PointGap](planners/PointGap)|○|Two parallel planes bound a separating gap at each configuration.|[Jiayu Fan et al., “Efficient Collision Avoidance for Autonomous Vehicles in Polygonal Domains,” IEEE Transactions on Transportation Electrification, 2025.](https://doi.org/10.1109/TTE.2024.3480141)|
|[PointPotentialOCP](planners/PointPotentialOCP)|○|A minimum-time optimal control problem uses signed potentials to keep obstacle points outside the vehicle footprint.|[Konstantin Kondak and Günter Hommel, “Computation of time optimal movements for autonomous parking of non-holonomic mobile platforms,” IEEE International Conference on Robotics and Automation, 2001.](https://doi.org/10.1109/ROBOT.2001.933030)|
|[ReducedSeed](planners/ReducedSeed)|×|A reduced initialization recovers the time step before the full trajectory solve.|[Yuqing Guo et al., “Down-Sized Initialization for Optimization-Based Unstructured Trajectory Planning by only Optimizing Critical Variables,” IEEE Transactions on Intelligent Vehicles, 2023.](https://doi.org/10.1109/TIV.2022.3163335)|
|[RegionInit](planners/RegionInit)|×|A target-aligned parking region guides the initialization of a time-optimal trajectory.|[Bai Li et al., “Spatio-temporal decomposition: a knowledge-based initialization strategy for parallel parking motion optimization,” Knowledge-Based Systems, 2016.](https://doi.org/10.1016/j.knosys.2016.06.008)|
|[RITP](planners/RITP)|○|Differential flatness enables iterative polynomial path optimization with collision-driven reweighting, followed by a quintic timing law.|[Zhouheng Li et al., “A rapid iterative trajectory planning method for automated parking through differential flatness,” Robotics and Autonomous Systems, 2024.](https://doi.org/10.1016/j.robot.2024.104816)|
|[SE2_NMPC](planners/SE2_NMPC)|○|A nonlinear predictive control formulation optimizes the time step and vehicle states using rotation-aware heading differences.|[Christoph Rösmann, Artemi Makarow, and Torsten Bertram, “Online motion planning based on nonlinear model predictive control with non-Euclidean rotation groups,” European Control Conference, 2021.](https://doi.org/10.23919/ECC54610.2021.9654872)|
|[SigPark](planners/SigPark)|×|A conservative chance constraint bounds collision risk during time optimization.|[Tianhao Liu et al., “Chance-Constrained Trajectory Optimization for Automatic Parking Based on Conservative Approximation,” IEEE Transactions on Vehicular Technology, 2024.](https://doi.org/10.1109/TVT.2023.3342421)|
|[SLiFS](planners/SLiFS)|×|Successive quadratic programs linearize constraints in a lifted vehicle model and update the feasible trajectory.|[Chaoyi Sun et al., “A successive linearization in feasible set algorithm for vehicle motion planning in unstructured and low-speed scenarios,” IEEE Transactions on Intelligent Transportation Systems, 2022.](https://doi.org/10.1109/TITS.2020.3041075)|
|[STC](planners/STC)|×|The planner constructs fixed safe corridors around the initial path and constrains vehicle-covering discs to those corridors during optimization.|[Bai Li et al., “Maneuver planning for automatic parking with safe travel corridors: A numerical optimal control approach,” European Control Conference, 2020.](https://doi.org/10.23919/ECC51009.2020.9143786)|
|[SuGlobal](planners/SuGlobal)|○|Path smoothing by direction precedes a global trajectory optimization with triangle-area constraints.|[Dongxu Su et al., “Hierarchical optimal planning and real-time tracking of parking trajectories based on risk field,” Control Engineering Practice, 2025.](https://doi.org/10.1016/j.conengprac.2025.106423)|
|[TDR_OBCA](planners/TDR_OBCA)|○|A time profile and distance-based dual initialization seed a nonlinear trajectory optimization with dual collision constraints.|[Runxin He et al., “TDR-OBCA: A reliable planner for autonomous driving in free-space environment,” American Control Conference, 2021.](https://doi.org/10.23919/ACC50511.2021.9483020)|
|[TPCKC](planners/TPCKC)|○|The optimizer accumulates key obstacle constraints across successive trajectory solves.|[Zijun Guo et al., “Fast optimization-based trajectory planning with cumulative key constraints for automated parking in unstructured environments,” IEEE Transactions on Vehicular Technology, 2025.](https://doi.org/10.1109/TVT.2025.3555954)|
|[TriangleArea](planners/TriangleArea)|○|A minimum-time optimal control problem uses triangle-area inequalities to separate vehicle and obstacle polygons.|[Bai Li and Zhijiang Shao, “A unified motion planning method for parking an autonomous vehicle in the presence of irregularly placed obstacles,” Knowledge-Based Systems, 2015.](https://doi.org/10.1016/j.knosys.2015.04.016)|
|[VPF](planners/VPF)|○|Virtual protection frames and corner connectors bound the swept vehicle footprint between adjacent trajectory samples.|[Zhiming Zhang et al., “A guaranteed collision-free trajectory planning method for autonomous parking,” IET Intelligent Transport Systems, 2021.](https://doi.org/10.1049/itr2.12028)|

### Knowledge-based

|Planner|Survey|Mechanism|Publication|
|---|:---:|---|---|
|[GuidanceRules](planners/GuidanceRules)|○|A guidance rule sets a straight preparation move followed by two reverse arcs with opposite steering angles.|[Jiyuan Tan et al., “Guidance control for parallel parking tasks,” IEEE/CAA Journal of Automatica Sinica, 2020.](https://doi.org/10.1109/JAS.2019.1911855)|
|[SlotLoop](planners/SlotLoop)|×|The planner registers a marked bay, retrieves an entry segment and searches for a connecting approach.|[Bo Zhang et al., “Enhanced Automated Valet Parking System Utilizing High-Definition Mapping and Loop Closure Detection,” IEEE Transactions on Intelligent Transportation Systems, 2026.](https://doi.org/10.1109/TITS.2025.3552400)|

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

The [configuration guide](protocol/README.md#settings-and-adaptations-by-planner) links each implementation to its defaults, numerical overrides, repeat count, charged input and collision samples. The [survey calculations](survey/README.md) report the 47 implementations linked to the 167 studies from these same trial records.

The [source papers](#methods-and-publications) describe the planning mechanisms. The table below records how each implementation handles these tasks. Each row links to the executable planner. The same vehicle limits, physical footprint and 1 cm planning allowance apply on every map. Settings were chosen on these twelve tasks to help the methods return usable motions and then held fixed across the maps. These results measure the implementations under those settings.

**Shared search** identifies calls charged for a stored hybrid A* search path. **400 poses** identifies the uniform time mesh used to check optimization outputs. Other methods submit their own discrete poses. See the [settings](protocol/selected_settings.json), [search records](protocol/shared_search.json) and [mesh registry](scoring/mesh_methods.json).

|Planner|Survey|Shared search|400 poses|Implementation on these tasks|
|---|:---:|:---:|:---:|---|
|[BetaPark](planners/BetaPark)|○|Yes|No|Supply the shared arc chain to the spline stage and preserve direction changes. Check the resulting trajectory at its native samples.|
|[BiRRT_HC](planners/BiRRT_HC)|○|No|No|Use a curvature-rate parameter of 0.17857 and retain native curvature for path timing. Apply the common body allowance once.|
|[BiRRT_HCR](planners/BiRRT_HCR)|×|No|No|Use a curvature-rate parameter of 1.5 and check collisions every 0.04 m. Evaluate the native curvature law when assigning speed.|
|[CC_PRM](planners/CC_PRM)|○|No|No|Use up to 30,000 roadmap nodes, 24 neighbors and an endpoint sampling bias of 0.35. Pass native curvature to the timing stage.|
|[LamirauxSmooth](planners/LamirauxSmooth)|○|Yes|No|Supply the geometric guide at 0.3 m spacing. Apply canonical continuous-steering connections and shortcut attempts to this guide.|
|[LaumondRS](planners/LaumondRS)|○|Yes|No|Supply the geometric guide at 0.3 m spacing. Fit connections recursively and preserve forward and reverse runs across arc joins.|
|[RTR_TTS](planners/RTR_TTS)|×|No|No|Allow 60 s for the geometric route and 35 s for subdivision. Sample collision checks at 0.05 m and output at 0.03 m.|
|[Sinusoid_RTR](planners/Sinusoid_RTR)|○|No|No|Use the rotation–translation guide for obstacle routing. Limit the steering parameter to 0.98 and subdivide before applying the common path clock.|
|[WadaPPR](planners/WadaPPR)|○|No|No|Approximate the region by sampling radii and entry headings and solving the connecting geometry. Retain the requested steering holds.|
|[AntiY](planners/AntiY)|×|No|No|Use one deterministic search configuration across the twelve maps. Test candidate connections with the common vehicle and static polygons.|
|[BackCC](planners/BackCC)|○|Yes|No|Use the shared path as the input to the continuous-curvature construction in Sections IV-C and IV-D. The common controller executes the result.|
|[BIAGT](planners/BIAGT)|×|No|No|Use a 0.35 m extension, 0.04 m collision sampling and a 5 m search padding on the static map.|
|[BicchiTangents](planners/BicchiTangents)|×|No|No|Construct arcs for the common turning radius and sample the output at 0.02 m. Time connected arcs in each direction as a single run.|
|[BL_Dijkstra](planners/BL_Dijkstra)|○|No|No|Use the benchmark rear axle and steering bounds when propagating the six actions. Export the resulting poses in gear order for path timing.|
|[CPRM](planners/CPRM)|○|No|No|Use 1,200 control nodes and 24 neighbors, with up to 400 query neighbors. Time the resulting sampled curve under the vehicle limits.|
|[DirectMap](planners/DirectMap)|○|No|No|Build the action tables from the rear-axle bicycle model. Index seven steering levels at 0.25 m and 5 degrees and refine the terminal connection.|
|[DPGrid](planners/DPGrid)|×|No|No|Refine to 0.1 m near the target, cap the search at 40 layers and export poses at 0.03 m spacing. Anchor the departure arc at the prescribed pose and apply angular tolerance at the internal grid join.|
|[GearQP](planners/GearQP)|○|Yes|Yes|Replace the mining truck with the benchmark car and supply the shared route to the speed and gear stages.|
|[GHATarget](planners/GHATarget)|×|No|Yes|Keep distinct forward and reverse actions. Apply the truck formulation to the benchmark passenger car and solve the selected candidate problems on the common mesh.|
|[GraphBellman](planners/GraphBellman)|×|No|No|Use 0.4 m spacing, 48 heading bins and a 0.4 s policy step. Limit the rollout to 2,000 steps.|
|[GuoStrategy](planners/GuoStrategy)|○|No|No|Fix the target bay and evaluate static maneuvers within the first feasible strategy. Moving-obstacle prediction and waiting fall outside these tasks.|
|[HA&#42;+CG](planners/HA_CG)|○|Yes|Yes|Refine search arcs by conjugate gradients. Match the endpoints of each gear segment by integrating the reconstructed curvature, then limit speed by steering rate, acceleration and braking.|
|[HJBA](planners/HJBA)|○|No|No|Charge the complete reachable-set and safe-candidate preparation to each attempt. Use up to eight search workers and attach one longitudinal profile per direction run.|
|[IMPlanner](planners/IMPlanner)|○|No|No|Build the field from the full static map on the planner clock. Query a four-by-two disc cover. No streaming sensor updates are simulated.|
|[JuniorCG](planners/JuniorCG)|×|Yes|Yes|Apply the Junior free-space smoothing stage to the shared route. Exclude the road-driving stack and check the fitted trajectory at 400 configurations.|
|[LianEHA](planners/LianEHA)|×|Yes|Yes|Use the shared search in the route initialization. The corridor rule classified each of these twelve routes as a single segment.|
|[OSEHS](planners/OSEHS)|○|No|No|Sample 24 circle directions. Decrease the step factor from 0.5 to 0.0625 and enforce a minimum step of 0.015 m.|
|[PrAC](planners/PrAC)|○|No|No|Use the Section V lattice in SE(2) with forward and reverse Reeds–Shepp transitions. The reusable lattice contains no task data. The higher-order example in the paper uses a different state space.|
|[RRTStarConnect](planners/RRTStarConnect)|○|No|No|Use the shared vehicle turning radius and body footprint for tree connections. Retain the original arc joins within each direction run.|
|[SCPSM](planners/SCPSM)|×|No|No|Build the corridor on a start-aligned grid with 0.15 m cells. Supply the marked bay and entrance used by TopoAVP and SlotLoop.|
|[SmoothBiRRT](planners/SmoothBiRRT)|×|No|No|Use the 4 × 2 cover with no extra mirror allowance. Preserve third-tree smoothing and assign one speed profile per direction run.|
|[SobolJoint](planners/SobolJoint)|×|No|Yes|Use deterministic samples and set rear steering and its rate to zero for the common bicycle model. Both stages run on the planner clock.|
|[StateRoadmap](planners/StateRoadmap)|○|No|No|Construct a common guide layout in start and goal coordinates. Estimate feasible intervals numerically and allow the search to choose their order.|
|[TEB](planners/TEB)|○|Yes|Yes|Build an initial finite-rate band from the search arcs, with stops at reversals. Use weights of 100,000,000 for actuator limits, 1,000,000 for dynamics and 100,000 for obstacles, with ten LM iterations per configured stage.|
|[TopoAVP](planners/TopoAVP)|×|No|Yes|Use the marked bay geometry. Run the three local searches sequentially and smooth the joined route with OBCA on the shared mesh size.|
|[WGRRT](planners/WGRRT)|○|No|No|Add 100 nodes per stage up to 500, using an 8 m neighborhood for the waypoint graph. Time the resulting circular primitives by direction run.|
|[AnytimePSRO](planners/AnytimePSRO)|×|Yes|Yes|Use 400 poses and a minimum interval of 0.001 s. Allow ten outer updates, retaining a completed incumbent during refinement.|
|[ArtRef](planners/ArtRef)|○|Yes|Yes|Initialize from the shared coarse route. Submit the planner's simulated motion on the 400-point mesh for separate execution by the common tracker.|
|[BOMP](planners/BOMP)|○|Yes|Yes|Warm-start both the trajectory and separation variables. Keep 31 pseudospectral nodes and interpolate to 400 uniformly timed obstacle checks.|
|[CaoNeighbor](planners/CaoNeighbor)|○|Yes|Yes|Use the Section V refinement stage with the shared search and its speed profile in place of the paper's front end.|
|[CubicSDO](planners/CubicSDO)|○|Yes|Yes|Use 133 elements with three intervals per element and shared endpoints, giving 400 uniformly timed configurations.|
|[DFTPAV_Path](planners/DFTPAV_Path)|○|Yes|Yes|Reserve curvature with a factor of 0.85 and use feasibility and obstacle weights of 5,000,000 and 1,000,000. Export the path for common timing.|
|[DL_IAPS_PJSO](planners/DL_IAPS_PJSO)|○|Yes|Yes|Place guide samples at 0.05 m spacing, shrink colliding anchor regions by a factor of 0.9 and retain the piecewise-jerk speed solution. Finish at rest with the final path steering angle.|
|[Eta3](planners/Eta3)|×|Yes|Yes|Fit the spline using 399 intervals and up to 600 iterations. Pass sampled curvature to the path timing stage.|
|[FanMSDF](planners/FanMSDF)|○|Yes|Yes|Use the shared seed to choose a local projection frame for each vehicle–obstacle pair. Time replaces the road coordinate to accommodate reversals.|
|[FuzzyGoal](planners/FuzzyGoal)|×|Yes|Yes|Use the paper's membership compromise with the shared initial trajectory. The fuzzy goals enter the optimizer directly.|
|[H_OBCA](planners/H_OBCA)|○|Yes|Yes|Use the buffered vehicle polygon with zero additional optimizer gap. Initialize the dual collision constraints along the guide and leave the final steering angle free.|
|[HuaTunnel](planners/HuaTunnel)|×|Yes|Yes|Substitute the shared route for the paper's graph search. Accumulate the tunnel residuals of the eight covering discs.|
|[HullLocal](planners/HullLocal)|○|Yes|Yes|Constrain both sets of vehicle corners against all obstacle vertices on each of the 399 intervals.|
|[HyperplaneOCP](planners/HyperplaneOCP)|×|Yes|Yes|Initialize the separating planes on a rate-bounded search path starting with straight wheels. Use 399 intervals, a free final steering angle and a 90 s native solver CPU limit.|
|[IndirectOCP](planners/IndirectOCP)|○|Yes|Yes|Fix the initial steering angle to zero in the boundary-value problem and leave terminal steering free. Stretch the gear-run starting profile by 1.15 and use barrier parameters 0.1 and 0.003.|
|[IPDDP](planners/IPDDP)|○|Yes|Yes|Apply the infeasible-start formulation to the shared seed, benchmark car and static polygons. Only a successful solver return qualifies.|
|[KinoDeform](planners/KinoDeform)|×|No|Yes|Set tree propagation to 0.04, limit deformation to 15 s per configured solve and export the deformation mesh for checking.|
|[LIOM](planners/LIOM)|○|Yes|Yes|Use a 4 × 2 disc cover, a finite-rate lift of the unmodified search arcs for the first corridor, 0.1 m expansion steps and up to 12 outer updates.|
|[PointGap](planners/PointGap)|○|Yes|Yes|Fit an independent plane direction and midpoint for each pose and obstacle. Check all vehicle corners and polygon vertices.|
|[PointPotentialOCP](planners/PointPotentialOCP)|○|Yes|Yes|Initialize the full IPOPT problem with the guide and use signed maximum potentials with a target of 1,200 obstacle samples. Enforce a stationary goal with free steering in the native solver.|
|[ReducedSeed](planners/ReducedSeed)|×|Yes|Yes|Start from a single shared route. Apply the reduced initialization and a triangle-area formulation without enumerating alternative homotopy classes.|
|[RegionInit](planners/RegionInit)|×|Yes|Yes|Expand the goal footprint against the static polygons and use the shared route in the space–time decomposition.|
|[RITP](planners/RITP)|○|Yes|Yes|Fit separate forward and reverse segments with a maximum polynomial degree of 20. Retain the time law generated after the geometry update and the wheel angle at arrival.|
|[SE2_NMPC](planners/SE2_NMPC)|○|Yes|Yes|Initialize 399 intervals with a finite-rate steering profile. Use the rear axle, wrapped heading differences, a straight-wheel departure and a stationary goal with free steering.|
|[SigPark](planners/SigPark)|×|Yes|Yes|Use deterministic quadrature with the shared initial guess. The physical tracking simulation uses the same fixed map as every other planner.|
|[SLiFS](planners/SLiFS)|×|Yes|Yes|Use the 4 × 2 vehicle cover and 400 poses. Linearize obstacle constraints in the lifted model with up to 600 iterations.|
|[STC](planners/STC)|×|Yes|Yes|Fit corridors to a 4 × 2 vehicle cover, using 0.03 m expansion steps and a 3 m extent. Keep these corridors fixed during the solve.|
|[SuGlobal](planners/SuGlobal)|○|Yes|Yes|Evaluate the global planning layer with the shared seed and the common tracker. The paper's separate dynamic risk-field tracker is outside this comparison.|
|[TDR_OBCA](planners/TDR_OBCA)|○|Yes|Yes|Use a strictly positive separation parameter of 0.000001 in the dual formulation with the common body allowance.|
|[TPCKC](planners/TPCKC)|○|Yes|Yes|Start each outer solve from the initial profile with the enlarged key-constraint set. Use up to 12 outer solves and a positive dual distance of 0.000001.|
|[TriangleArea](planners/TriangleArea)|○|Yes|Yes|Eliminate explicit corner variables, retain the native area margin of 0.01 and apply no additional distance margin beyond the buffered body.|
|[VPF](planners/VPF)|○|Yes|Yes|Start from a gear-run profile, impose the configured jerk limit of 20 and retain the corner connectors between consecutive protection frames.|
|[GuidanceRules](planners/GuidanceRules)|○|No|No|Fit the two reverse arcs to the requested heading with unequal arc angles. Retain the straight preparation move and the two-arc sequence.|
|[SlotLoop](planners/SlotLoop)|×|No|No|Use the same bay corners and entrance as SCPSM and TopoAVP. Construct a 636-segment library for the common car in local bay coordinates.|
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

The first check verifies file hashes, the planner registry, trial identifiers, cost components, case minima, losses and the tables on this page. The replay check drives the simulated vehicle with the recorded closed-loop NMPC commands for [73 individual examples](results/examples) at steps of at most 1 ms and checks scores and final pose errors. To inspect one example, replay its recorded commands. To recompute the controls, build the tracking library and use `--retrack`.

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

[Trial records](results/trials400.json) retain the original planner timings, inputs to the cost function and counts for both contact checks. [Method records](results/methods.json) supply the categories, citations and review membership. Each scored trial includes signed final coordinate errors and absolute wrapped heading error. Each admitted trial records whether execution stopped early. The Boolean `scored` identifies the rows with execution metrics. The [replay examples](results/examples) retain the reference, native direction schedule for paths, submitted collision poses and applied controls. The workbook and the README share the same results.

Run `python results/build_readme.py` to regenerate this page. With Matplotlib installed, `python figures/draw_cases.py` regenerates the twelve current case plots. The [plot files](figures/data) contain the reconstructed path (x, y, heading), the full timed reference (t, x, y, heading, speed, steering), the 400 optimization poses and timestamps, and 1,501 display samples (execution time, reference speed at matched progress, tracked speed, tracked x and y). Collision counts use the original scoring grids. Run python figures/draw_overview.py to draw the survey overview from those same paths.
