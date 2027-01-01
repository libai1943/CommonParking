# CommonParking

**[Author Accepted Manuscript (PDF, 18 pages)](survey/accepted-manuscript.pdf)** · [Download PDF](survey/accepted-manuscript.pdf?raw=1) · [Study selection and evidence](https://github.com/libai1943/AutomatedParkingSurveyLog)

> **A Survey of Motion Planning Methods in Automated Parking: Methodologies, Benchmarks, and Future Perspectives**
>
> Bai Li, Xiaohan Yang, Zhijiang Shao, Li Li, Youmin Zhang, and Yaonan Wang
>
> Accepted for publication in *[IEEE Transactions on Systems, Man, and Cybernetics: Systems](https://www.ieeesmc.org/publications/transactions-on-smc-systems/)* on **26 December 2026**.

The PDF is the peer-reviewed author manuscript before IEEE copyediting and typesetting. Section IX-C introduces CommonParking, Table II compares 38 planners, and Figure 10 shows how solution quality evolves with planning time.

**50 planners · 12 parking tasks · 4,428 timed attempts**

[Scenes](#parking-scenes) · [Evaluator](#evaluator) · [Cost](#cost-of-a-contact-free-execution) · [Timing](#timing-and-repeatability) · [Figure 10](#cost-improvements-within-a-call) · [12 case tables](#results-by-case) · [Overall results](#overall-results) · [Methods and publications](#methods-and-publications) · [Adaptations](#implementation-adaptations) · [Run and verify](#run-and-verify) · [Download Excel](results/CommonParking.xlsx?raw=true)

CommonParking tests 50 planners on the same twelve static parking tasks. **Success** measures whether the planner returned an admissible open-loop solution. **Cost and loss** compare contact-free executions under a common controller. **Planning time** is reported separately for every attempt.

The [survey subset](survey/README.md) contains the 38 planners that cite at least one of the 167 studies reviewed in detail. The other 12 draw exclusively on studies from the broader collection of 805. The [paper-to-code index](protocol/literature_map.csv) lists every source for methods drawing on multiple studies. The [workbook](results/CommonParking.xlsx?raw=true) contains all 50 planners, with individual attempts below each case table.

**Windows quick start**  ·  [Installation and commands](SETUP.md#quick-start-on-windows)

Download the whole repository and extract it. Run **RunCommonParking.cmd** to build the tools, execute the registered trials and assemble the result tables. Use an installed 64-bit Python 3.12 and MATLAB with the listed toolboxes. Fresh optimization requires your own COIN-HSL library with MA57. The launcher can install the pinned Python packages and Zig in a private environment.

| Command from the repository root | What it checks |
|---|---|
| `.\RunCommonParking.cmd -VerifyOnly` | File hashes, trial identifiers, seeds, timing and packaged evidence with standard Python only |
| `.\RunCommonParking.cmd -Replay` | Rebuild references and replay the recorded commands without calling a planner or MA57 |
| `.\RunCommonParking.cmd -Smoke` | Run every planner on case 3, trial 1, and evaluate the returned motions |
| `.\RunCommonParking.cmd` | Run a new full campaign and generate the workbook and tables |

For one archived planner, add `-Planner TDR_OBCA` to `-Replay`. A fresh solve can differ from a command replay, especially when a deadline determines which parallel branches return.

## Parking scenes

![The twelve parking scenes, with gray obstacles, a green starting vehicle, a red goal and blue planned footprints.](figures/survey-fig9.png)

**Task overview.** Read left to right, then top to bottom. Gray polygons are obstacles. Green and red arrows show the initial and target headings. The blue line traces the rear-axle midpoint. Translucent rectangles show the physical vehicle about every 0.8 m along an open-loop path produced by hybrid A\* search and conjugate-gradient smoothing (HA&#42;+CG).

The [overview (PDF)](figures/survey-fig9.pdf) and the [case tables](#results-by-case) use the same HA&#42;+CG trial on each map. Each case plot pairs its footprints with the reference and tracked speeds.

Choose a task to see its map, maneuver and all 50 results. The [case catalog](cases/CaseCatalog.csv) lists the exact poses and scenario sources.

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

An admitted plan can lead to contact during tracking. An execution without contact can still finish outside the open-loop pose tolerances. The score charges final pose errors continuously. Read mean loss together with the number of tasks that contributed scores.

1. **Finish each planning stage within 100 s.** The planner must report a complete result that meets the applicable termination or progress criterion. A failed solver iterate alone cannot qualify. The [output adapter](scoring/ExportSceneReferences.m) checks the selected candidate, and the [solver report](results/solver_flags.json) records the outcomes.
2. **Connect the prescribed poses.** The submitted start pose and the timed reference must match the task start within 10⁻⁶ in metres and radians, with starting speed within 10⁻⁶ m/s of zero. At the open-loop goal the absolute error must be at most 5 cm in each coordinate and at most 1° in wrapped heading. The final speed must be within 0.01 m/s of rest. The [validity checks](scoring/local_tracking.py) check sample integrity, adjacent increments, a lower bound on travel time and motion limits. The numerical tolerance on physical bounds is 0.001 in each quantity’s SI units. The initial state has the stricter tolerances given here.
3. **Check the start and the submitted footprints.** The timed reference must start with the front wheels straight (numerical tolerance 10⁻⁶ rad). Any contact at a submitted configuration disqualifies the plan. A rejected trial contributes its planning time and receives no execution cost or loss.

The vehicle has a 2.8 m wheelbase, 0.96 m front overhang, 0.929 m rear overhang and 1.942 m width. Speed is bounded by 2.5 m/s in either direction, acceleration by 1 m/s², steering angle by 0.7 rad and steering rate by 0.5 rad/s. The base planning envelope extends each side by 1 cm. Some planners use additional internal search margins. Both collision tests use the uninflated physical rectangle.

### Which configurations are checked

| Stage | Samples and interpretation |
|---|---|
| Open loop · p | For a numerical optimizer, test the 400 collision configurations on its equally spaced time mesh, including both endpoints. For every other output, test the original discrete path or trajectory poses. Divide the number of poses in contact by the number checked. Extra interpolation points do not enter this count. |
| Tracking reference | A trajectory keeps its native timing. A path receives a speed profile, with a stop at each change of direction. |
| Execution time T | Elapsed simulation time through the final stop, including steering at rest and braking. |
| Closed loop · q | The simulated bicycle advances in steps of at most 1 ms during both feedback updates and the final stopping sequence. The contact fraction q counts executed frames in contact divided by all executed frames, including the first and last. |
| Contact | The [separating-axis test](scoring/scene_geometry.py) checks each vehicle rectangle against the obstacle polygons. Touching counts as contact. A sample touching two obstacles counts once. Both p and q lie between zero and one. |

Only the submitted configurations enter the open-loop collision test. The timed tracking reference can differ from these samples or cross an obstacle between them. The tracked vehicle can still clear that obstacle. Execution contact is checked separately at every simulated frame. [Three worked examples](scoring/README.md#limits-of-the-sample-checks) illustrate these distinctions.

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

**Reference and loss.** For each task, R is the lowest individual score across all 50 planners on that task. **Loss (%) = 100 × (J − R) / R**. A run attaining R has zero loss. A dash means no score and carries no numerical weight.

### Timing and repeatability

**Planning.** Every call starts from the task geometry, the prescribed vehicle and its own random seed. The [stage inventory](protocol/timing.json) defines the clock for each implementation.

| Type of call | First stage | Second stage | Reported time |
|---|---|---|---|
| Single stage | Planning, up to 100 s | — | Full measured wall time |
| Search followed by refinement | Search and initialization checks, up to 100 s | Downstream planner, up to 100 s | Sum of both measured intervals |
| Guidance followed by search | Task-specific guidance, up to 100 s | Branch search, up to 100 s | Sum of both measured intervals |


For example, a 20 s search followed by 99 s of optimization contributes 119 s to the planning-time mean. A single 101 s stage exceeds its limit. Unused seconds cannot transfer between stages. The clock stops at return and includes failed attempts.

The [runner](RunPlanner.m) records the first interval in **seed_search_s** or **guidance_s**, and the final or only interval in **solver_stage_s**. Their sum is **planning_s**. For a single stage the first interval is zero. Each two-stage call recomputes its own initialization. Every hybrid A* search starts afresh. For complete routes from [the common initializer](+cp/SearchSeed.m), the first stage also checks the swept vehicle body. Each stage has its own 100 s limit. In a fresh run, the first solution time is recorded without changing the deadline. A method can return earlier when its search ends or its convergence criterion is met. A regular call includes the time to return the result. If either stage exceeds 100 s the call fails admission. For the published comparison tables, including Table II, methods with a first-solution cutoff could spend at most as long refining a solution as finding it, within the stage budget. The [measured sources](protocol/measurements.md) preserve those clocks. Figure 10 allows refinement through the full stage budget.

**Task preparation.** The clock includes case-specific maps, candidate generation, all search work and any solver setup for the task. Software installation and compilation take place before the batch. One trial runs at a time. HJBA recomputes task-specific guidance on every call and uses parallel workers for its branches. The elapsed time depends on the host and load.

**Execution.** For a scored run, `execution_s` measures elapsed simulated time through the last physical stop. The reference clock guides tracking and can differ from elapsed simulation time. Only the chassis clock contributes to the duration term in J.

The seed is `261210000 + 100 × case_id + trial`, with indices starting at one. A randomized planner may connect directly before its first draw, or select the same path after different searches. The [trial records](results/trials400.json) expose action, search and shortcut counts where the planner provides them. For methods using the anytime clock, first_solution_s and current_deadline_s refer to the active stage alone. Run [the repeat audit](tests/audit_repeats.py) to compare seeds, control hashes and scored outcomes. Each implementation uses the same [settings](protocol/selected_settings.json) across all cases. These settings were adapted on the twelve cases. The figures and scores describe this benchmark and the recorded implementations.

A seed fixes the pseudorandom stream. A time limit can stop two runs at different points in that stream. Parallel completion order can also change the candidates available at the deadline. The archived path or trajectory identifies the outcome of that call.

[Scoring code](scoring/local_tracking.py) · [Tracker weights](scoring/tracker_settings.json) · [Reference construction](evaluation/+cpe/MakeReference.m) · [Aggregation code](scoring/aggregate.py) · [Protocol details](scoring/README.md)

### Cost improvements within a call

[Figure 10](figures/frontiers/README.md) follows **12 survey planners over 2,580 calls** on the twelve tasks. Seven randomized planners run 30 times per task and five deterministic planners run once. The linear time axis runs from 0 to 100 s from the start of search or refinement, including the time to find the first solution.

<a href="figures/frontiers/figure10.pdf"><img src="figures/frontiers/figure10.png" width="510" alt="Figure 10. Best execution cost relative to the first score over 100 seconds."></a>

The [planners](experiments/anytime/roster.json) record their own improvements. The evaluator scores the candidates afterward. In [1,201 of 1,686 calls (71%)](figures/frontiers/calls.csv) with multiple scores, the last scored candidate cost more than an earlier one. The curves retain the lowest cost available so far. [Verify the count](figures/frontiers/README.md#verify-the-count), [reconstruct the curves](figures/frontiers/README.md#reproduce-the-figure-and-the-reported-percentages) or [run the experiment](experiments/anytime/README.md). The tables below use final outputs from separate calls.

## Results by case

**Ranking.** The twelve case tables and the [overall table](#overall-results) rank planners by unrounded mean **Loss %**, lowest first. Bold highlights the lowest mean loss in the table. Exact ties use higher success, then shorter mean planning time, then the planner identifier. A dash indicates an unavailable value. Unscored entries follow scored entries. [Ranking and coverage](scoring/README.md#ranking-and-coverage) gives an example.

**Reading a row.** Solved and Success count accepted plans over all calls. Plan s averages elapsed planning time over every call, including failures. Execution s, the five [cost components](#cost-of-a-contact-free-execution), Mean cost and Loss % average scored trials only. Open contacts counts calls rejected for contact at submitted poses. Contact runs counts accepted calls with simulated contact. Stalled counts early stops, which can overlap contact runs.

**Case reference.** The reference above each table is the lowest-cost individual execution with no contact. A randomized planner can supply that run and still have a positive mean loss. The [workbook](results/CommonParking.xlsx?raw=true) includes individual trials below each case table.

The footprints and signed speeds use **HA&#42;+CG, trial 1** throughout. The path length follows the submitted rear-axle polyline. The blue profile is the timed reference and the dashed orange profile is the simulated response.

[01](#case-01) · [02](#case-02) · [03](#case-03) · [04](#case-04) · [05](#case-05) · [06](#case-06) · [07](#case-07) · [08](#case-08) · [09](#case-09) · [10](#case-10) · [11](#case-11) · [12](#case-12)

### Case 01

**Parallel · open slot.** Two parked cars and a curb define a nominal 7.0 m parallel slot. The vehicle starts oblique to the curb.

![Case 01. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-01.png)

**Case reference cost 1,099.749** · HyperplaneOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open contacts|Contact runs|Stalled|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|HyperplaneOCP|Numerical optimization|**0**|1,099.749|1/1|100.0%|3.013|10.651|1,065.106|24.661|0|0|0|1.996|3.841|4.145|
|SE2_NMPC|Numerical optimization|1.03|1,111.117|1/1|100.0%|4.473|10.567|1,056.675|26.455|0|0|0|6.717|4.825|16.446|
|IndirectOCP|Numerical optimization|2.56|1,127.903|1/1|100.0%|2.402|10.986|1,098.588|25.718|0|0|0|1.368|0.096|2.134|
|VPF|Numerical optimization|21.41|1,335.175|1/1|100.0%|3.557|12.489|1,248.913|21.504|0|0|0|10.376|7.615|46.768|
|PointGap|Numerical optimization|28.44|1,412.541|1/1|100.0%|1.536|13.903|1,390.294|18.174|0|0|0|2.262|0.049|1.763|
|FanMSDF|Numerical optimization|31.68|1,448.144|1/1|100.0%|1.741|13.764|1,376.389|21.188|0|0|0|6.287|8.885|35.394|
|AnytimePSRO|Numerical optimization|34.95|1,484.059|1/1|100.0%|2.294|11.238|1,123.806|24.939|0|0|0|19.110|36.943|279.261|
|ReducedSeed|Numerical optimization|37.78|1,515.257|1/1|100.0%|2.952|11.064|1,106.369|26.581|0|0|0|56.739|38.305|287.264|
|TriangleArea|Numerical optimization|38.89|1,527.478|1/1|100.0%|3.960|11.047|1,104.706|26.592|0|0|0|63.720|38.310|294.151|
|GHATarget|Sampling and search|43.25|1,575.411|1/1|100.0%|2.148|14.243|1,424.285|17.331|0|0|0|18.158|6.737|108.901|
|CubicSDO|Numerical optimization|44.06|1,584.276|1/1|100.0%|1.772|15.535|1,553.545|19.837|0|0|0|1.603|6.134|3.157|
|STC|Numerical optimization|51.66|1,667.879|1/1|100.0%|1.949|11.410|1,141.024|26.233|0|0|0|56.615|68.188|375.819|
|HullLocal|Numerical optimization|54.96|1,704.206|1/1|100.0%|4.788|16.833|1,683.264|16.687|0|0|0|2.331|0.043|1.881|
|SigPark|Numerical optimization|59.81|1,757.476|1/1|100.0%|2.426|16.063|1,606.315|18.986|0|0|0|18.547|1.200|112.428|
|HuaTunnel|Numerical optimization|60.68|1,767.104|1/1|100.0%|6.806|16.403|1,640.275|17.343|0|0|0|14.530|4.123|90.833|
|SuGlobal|Numerical optimization|61.53|1,776.391|1/1|100.0%|1.759|16.077|1,607.695|25.329|0|0|0|25.731|3.466|114.170|
|GuoStrategy|Sampling and search|71.68|1,888.026|1/1|100.0%|0.411|18.577|1,857.686|24.542|0|0|0|1.089|0.205|4.503|
|JuniorCG|Sampling and search|80.67|1,986.904|1/1|100.0%|0.179|19.566|1,956.582|25.219|0|0|0|1.960|0.124|3.019|
|CaoNeighbor|Numerical optimization|83.52|2,018.276|1/1|100.0%|1.104|18.909|1,890.857|17.165|0|0|0|6.113|1.396|102.744|
|WadaPPR|Geometric|86.54|2,051.504|1/1|100.0%|0.062|19.914|1,991.408|27.130|0|0|0|0.796|0.168|32.001|
|TDR_OBCA|Numerical optimization|99.92|2,198.622|1/1|100.0%|3.153|17.463|1,746.283|27.650|0|0|0|18.300|111.314|295.076|
|BetaPark|Geometric|104.72|2,251.434|1/1|100.0%|1.801|22.186|2,218.576|26.521|0|0|0|3.002|0.479|2.857|
|TEB|Sampling and search|109.70|2,306.193|30/30|100.0%|4.778|22.751|2,275.128|26.807|0|0|0|0.530|0.012|3.717|
|IPDDP|Numerical optimization|112.68|2,338.939|1/1|100.0%|1.262|21.894|2,189.357|21.252|0|0|0|19.180|7.673|101.477|
|HA&#42;+CG|Sampling and search|113.04|2,342.888|1/1|100.0%|2.024|23.125|2,312.479|27.991|0|0|0|0.969|0.169|1.281|
|LIOM|Numerical optimization|119.51|2,414.007|1/1|100.0%|2.768|22.695|2,269.541|25.882|0|0|0|37.657|6.349|74.578|
|BackCC|Sampling and search|182.06|3,101.933|1/1|100.0%|0.156|30.597|3,059.750|37.628|0|0|0|2.147|0.195|2.213|
|GearQP|Sampling and search|195.00|3,244.307|1/1|100.0%|2.644|30.493|3,049.295|18.909|0|0|0|18.341|0.312|157.449|
|BiRRT_HC|Geometric|198.77|3,285.701|30/30|100.0%|0.043|32.135|3,213.478|53.687|0|0|0|2.435|1.025|15.077|
|BiRRT_HCR|Geometric|239.53|3,734.006|30/30|100.0%|0.131|36.734|3,673.386|49.237|0|0|0|2.379|0.306|8.699|
|CC_PRM|Geometric|267.58|4,042.461|30/30|100.0%|0.208|39.862|3,986.192|48.522|0|0|0|2.625|0.378|4.744|
|ArtRef|Numerical optimization|268.80|4,055.827|1/1|100.0%|3.197|38.149|3,814.925|21.865|0|0|0|192.340|5.260|21.436|
|RITP|Numerical optimization|308.76|4,495.344|1/1|100.0%|0.224|44.716|4,471.551|22.950|0|0|0|0.357|0.163|0.323|
|DirectMap|Sampling and search|325.77|4,682.381|1/1|100.0%|4.086|16.002|1,600.160|27.488|0|0|0|558.764|108.235|2,387.733|
|IMPlanner|Sampling and search|474.88|6,322.267|1/1|100.0%|0.122|17.096|1,709.573|33.432|0|0|0|42.842|157.953|4,378.467|
|LamirauxSmooth|Geometric|550.64|7,155.374|30/30|100.0%|0.839|70.052|7,005.156|135.423|0|0|0|1.100|0.285|13.410|
|AntiY|Sampling and search|557.51|7,230.959|1/1|100.0%|0.075|18.281|1,828.134|33.106|0|0|0|398.327|28.519|4,942.873|
|StateRoadmap|Sampling and search|788.86|9,775.229|1/1|100.0%|1.847|16.701|1,670.079|25.939|0|0|0|1,331.864|1,083.992|5,663.356|
|Sinusoid_RTR|Geometric|827.45|10,199.581|19/30|63.3%|2.818|99.404|9,940.409|203.136|0|0|0|2.832|1.448|51.756|
|HJBA|Sampling and search|1,031.82|12,447.151|30/30|100.0%|43.256|22.923|2,292.259|38.573|0|24|0|738.143|801.127|8,577.049|
|RTR_TTS|Geometric|1,071.73|12,886.065|26/30|86.7%|2.617|127.034|12,703.394|147.614|0|0|0|1.587|0.451|33.019|
|RRTStarConnect|Sampling and search|1,233.23|14,662.144|30/30|100.0%|0.067|22.283|2,228.308|38.668|0|20|0|975.428|649.417|10,770.322|
|PrAC|Sampling and search|1,353.72|15,987.314|1/1|100.0%|0.160|19.978|1,997.781|32.463|0|0|0|1,633.707|646.072|11,677.290|
|LaumondRS|Geometric|16,314.62|180,519.676|30/30|100.0%|0.166|17.332|1,733.184|24.699|0|5|0|2,197.903|3,935.150|172,628.739|
|WGRRT|Sampling and search|16,807.26|185,937.474|30/30|100.0%|0.351|41.918|4,191.829|68.329|0|20|0|3,786.438|3,560.302|174,330.576|
|H_OBCA|Numerical optimization|—|—|1/1|100.0%|2.426|—|—|—|0|1|0|—|—|—|
|BOMP|Numerical optimization|—|—|1/1|100.0%|8.158|—|—|—|0|1|0|—|—|—|
|OSEHS|Sampling and search|—|—|1/1|100.0%|16.610|—|—|—|0|1|0|—|—|—|
|BL_Dijkstra|Sampling and search|—|—|1/1|100.0%|28.239|—|—|—|0|1|0|—|—|—|
|BicchiTangents|Sampling and search|—|—|0/1|0.0%|0.210|—|—|—|0|—|—|—|—|—|

[Case data](cases/Case01.mat) · [Plot data](figures/data/HA_CG_01_01.npz) · [Cost key](#cost-of-a-contact-free-execution) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-02)

### Case 02

**Parallel · compact slot.** The start and goal match the first task. Shortening the nominal slot to 5.9 m reduces the space available for swinging the front end.

![Case 02. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-02.png)

**Case reference cost 1,324.214** · HyperplaneOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open contacts|Contact runs|Stalled|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|HyperplaneOCP|Numerical optimization|**0**|1,324.214|1/1|100.0%|9.099|12.774|1,277.362|31.853|0|0|0|0.836|5.874|8.289|
|SE2_NMPC|Numerical optimization|5.40|1,395.722|1/1|100.0%|13.235|12.673|1,267.279|33.717|0|0|0|14.516|17.997|62.213|
|FanMSDF|Numerical optimization|22.29|1,619.414|1/1|100.0%|7.369|15.729|1,572.853|28.274|0|0|0|1.251|8.029|9.007|
|TriangleArea|Numerical optimization|27.01|1,681.919|1/1|100.0%|7.113|14.815|1,481.503|29.276|0|0|0|35.710|17.721|117.709|
|PointGap|Numerical optimization|27.17|1,684.013|1/1|100.0%|7.032|16.555|1,655.458|24.131|0|0|0|1.616|0.279|2.528|
|ReducedSeed|Numerical optimization|29.82|1,719.128|1/1|100.0%|8.175|15.272|1,527.236|29.569|0|0|0|36.022|15.666|110.635|
|AnytimePSRO|Numerical optimization|30.95|1,734.070|1/1|100.0%|8.074|14.784|1,478.380|26.721|0|0|0|43.259|25.608|160.102|
|VPF|Numerical optimization|34.65|1,783.049|1/1|100.0%|11.556|17.363|1,736.254|26.651|0|0|0|1.062|4.870|14.213|
|STC|Numerical optimization|47.21|1,949.315|1/1|100.0%|7.856|17.302|1,730.154|56.933|0|0|0|30.812|19.162|112.254|
|SuGlobal|Numerical optimization|48.34|1,964.290|1/1|100.0%|7.325|17.503|1,750.298|26.555|0|0|0|24.720|5.076|157.640|
|HullLocal|Numerical optimization|54.17|2,041.540|1/1|100.0%|10.332|20.146|2,014.592|22.509|0|0|0|1.556|0.250|2.634|
|CubicSDO|Numerical optimization|57.69|2,088.125|1/1|100.0%|7.756|20.423|2,042.335|27.169|0|0|0|1.500|8.776|8.344|
|GHATarget|Sampling and search|61.39|2,137.152|1/1|100.0%|2.081|18.911|1,891.077|35.561|0|0|0|36.918|8.918|164.678|
|JuniorCG|Sampling and search|66.33|2,202.565|1/1|100.0%|5.902|21.640|2,163.963|32.050|0|0|0|1.602|0.347|4.601|
|SigPark|Numerical optimization|77.07|2,344.790|1/1|100.0%|8.914|21.236|2,123.592|26.077|0|0|0|24.844|2.367|167.909|
|CaoNeighbor|Numerical optimization|80.38|2,388.575|1/1|100.0%|6.857|22.020|2,201.994|22.751|0|0|0|16.711|2.960|144.159|
|TEB|Sampling and search|98.03|2,622.307|30/30|100.0%|11.828|25.792|2,579.218|33.920|0|0|0|2.872|0.268|6.030|
|LIOM|Numerical optimization|105.64|2,723.146|1/1|100.0%|8.864|25.541|2,554.093|53.282|0|0|0|30.493|8.141|77.137|
|HA&#42;+CG|Sampling and search|106.33|2,732.212|1/1|100.0%|7.183|26.880|2,688.007|35.793|0|0|0|1.650|0.037|6.724|
|IPDDP|Numerical optimization|107.92|2,753.320|1/1|100.0%|6.418|25.662|2,566.169|21.295|0|0|0|41.074|13.005|111.776|
|BetaPark|Geometric|107.97|2,753.958|1/1|100.0%|11.423|27.097|2,709.730|34.268|0|0|0|5.006|1.281|3.673|
|HuaTunnel|Numerical optimization|136.45|3,131.113|1/1|100.0%|12.944|28.766|2,876.555|45.940|0|0|0|26.084|13.084|169.450|
|BackCC|Sampling and search|137.26|3,141.886|1/1|100.0%|6.007|30.854|3,085.431|50.114|0|0|0|2.701|1.392|2.247|
|GearQP|Sampling and search|190.56|3,847.667|1/1|100.0%|8.481|35.573|3,557.345|25.308|0|0|0|41.237|11.325|212.452|
|ArtRef|Numerical optimization|234.02|4,423.147|1/1|100.0%|8.768|43.660|4,366.004|28.164|0|0|0|5.161|4.156|19.661|
|RITP|Numerical optimization|236.05|4,450.070|1/1|100.0%|5.985|44.193|4,419.258|27.986|0|0|0|0.835|1.716|0.277|
|BiRRT_HC|Geometric|268.01|4,873.231|30/30|100.0%|5.743|47.663|4,766.268|85.671|0|1|0|3.160|1.486|16.645|
|BiRRT_HCR|Geometric|388.48|6,468.545|10/30|33.3%|82.141|63.530|6,353.027|97.326|0|0|0|2.699|0.357|15.136|
|CC_PRM|Geometric|603.53|9,316.188|30/30|100.0%|14.559|91.359|9,135.850|172.258|0|0|0|2.924|0.396|4.759|
|RRTStarConnect|Sampling and search|714.32|10,783.303|30/30|100.0%|3.338|26.813|2,681.298|44.715|0|23|0|1,213.226|565.721|6,278.344|
|IMPlanner|Sampling and search|793.22|11,828.152|1/1|100.0%|0.063|19.800|1,980.000|33.099|0|0|0|1,399.610|947.904|7,467.540|
|Sinusoid_RTR|Geometric|1,211.14|17,362.287|13/30|43.3%|4.362|166.312|16,631.224|508.896|0|0|0|12.938|0.921|208.308|
|LamirauxSmooth|Geometric|1,400.86|19,874.584|30/30|100.0%|8.158|194.011|19,401.137|413.184|0|0|0|3.389|3.334|53.540|
|RTR_TTS|Geometric|2,097.51|29,099.750|24/30|80.0%|2.776|288.038|28,803.759|253.976|0|0|0|2.326|1.015|38.674|
|LaumondRS|Geometric|3,806.99|51,736.868|30/30|100.0%|6.208|26.184|2,618.400|40.638|0|27|0|1,161.866|2,206.135|45,709.829|
|HJBA|Sampling and search|4,409.64|59,717.324|30/30|100.0%|43.200|23.058|2,305.847|35.759|0|24|0|1,045.409|2,182.915|54,147.394|
|WGRRT|Sampling and search|10,188.28|136,238.835|27/30|90.0%|1.982|55.832|5,583.199|87.379|0|26|0|1,146.448|4,808.495|124,613.314|
|H_OBCA|Numerical optimization|—|—|1/1|100.0%|8.112|—|—|—|0|1|0|—|—|—|
|BOMP|Numerical optimization|—|—|1/1|100.0%|15.004|—|—|—|0|1|0|—|—|—|
|TDR_OBCA|Numerical optimization|—|—|1/1|100.0%|15.377|—|—|—|0|1|0|—|—|—|
|OSEHS|Sampling and search|—|—|1/1|100.0%|17.552|—|—|—|0|1|0|—|—|—|
|AntiY|Sampling and search|—|—|0/1|0.0%|0.021|—|—|—|0|—|—|—|—|—|
|PrAC|Sampling and search|—|—|0/1|0.0%|0.052|—|—|—|0|—|—|—|—|—|
|BicchiTangents|Sampling and search|—|—|0/1|0.0%|0.175|—|—|—|0|—|—|—|—|—|
|WadaPPR|Geometric|—|—|0/1|0.0%|0.902|—|—|—|0|—|—|—|—|—|
|StateRoadmap|Sampling and search|—|—|0/1|0.0%|1.405|—|—|—|0|—|—|—|—|—|
|DirectMap|Sampling and search|—|—|0/1|0.0%|3.008|—|—|—|0|—|—|—|—|—|
|GuoStrategy|Sampling and search|—|—|0/1|0.0%|7.760|—|—|—|0|—|—|—|—|—|
|IndirectOCP|Numerical optimization|—|—|0/1|0.0%|9.931|—|—|—|0|—|—|—|—|—|
|BL_Dijkstra|Sampling and search|—|—|0/1|0.0%|31.340|—|—|—|0|—|—|—|—|—|

[Case data](cases/Case02.mat) · [Plot data](figures/data/HA_CG_02_01.npz) · [Cost key](#cost-of-a-contact-free-execution) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-03)

### Case 03

**Perpendicular · skewed neighbors.** The two neighboring vehicles are skewed relative to the bay. The rear wall limits how far the vehicle can back in while straightening.

![Case 03. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-03.png)

**Case reference cost 989.917** · IndirectOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open contacts|Contact runs|Stalled|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|IndirectOCP|Numerical optimization|**0**|989.917|1/1|100.0%|1.735|9.695|969.523|18.296|0|0|0|0.514|0.045|1.540|
|HyperplaneOCP|Numerical optimization|0.55|995.329|1/1|100.0%|1.938|9.481|948.066|18.713|0|0|0|2.805|0.769|24.977|
|SE2_NMPC|Numerical optimization|7.50|1,064.125|1/1|100.0%|2.504|9.434|943.361|19.563|0|0|0|19.415|15.240|66.546|
|AnytimePSRO|Numerical optimization|9.12|1,080.208|1/1|100.0%|2.025|9.622|962.218|18.680|0|0|0|5.134|24.300|69.876|
|TriangleArea|Numerical optimization|10.10|1,089.930|1/1|100.0%|2.288|9.482|948.160|19.453|0|0|0|8.926|28.682|84.708|
|ReducedSeed|Numerical optimization|11.82|1,106.937|1/1|100.0%|2.286|9.484|948.429|19.457|0|0|0|6.781|28.879|103.390|
|H_OBCA|Numerical optimization|16.72|1,155.405|1/1|100.0%|2.748|11.394|1,139.382|14.186|0|0|0|0.633|0.067|1.137|
|PointGap|Numerical optimization|28.09|1,267.949|1/1|100.0%|1.390|12.551|1,255.085|11.239|0|0|0|0.391|0.019|1.214|
|CubicSDO|Numerical optimization|29.66|1,283.481|1/1|100.0%|2.704|12.504|1,250.355|16.197|0|0|0|0.563|1.947|14.420|
|SuGlobal|Numerical optimization|33.05|1,317.052|1/1|100.0%|2.497|12.538|1,253.799|13.050|0|0|0|2.414|0.716|47.072|
|FanMSDF|Numerical optimization|38.53|1,371.320|1/1|100.0%|1.913|13.044|1,304.356|20.919|0|0|0|0.795|0.222|45.028|
|SigPark|Numerical optimization|40.87|1,394.480|1/1|100.0%|2.760|13.086|1,308.646|15.153|0|0|0|2.771|1.365|66.545|
|BOMP|Numerical optimization|47.43|1,459.417|1/1|100.0%|7.532|14.284|1,428.441|12.244|0|0|0|0.230|0.018|18.483|
|BicchiTangents|Sampling and search|54.71|1,531.485|1/1|100.0%|0.178|13.403|1,340.250|17.644|0|0|0|26.076|101.473|46.042|
|TDR_OBCA|Numerical optimization|55.72|1,541.462|1/1|100.0%|3.607|14.331|1,433.082|18.297|0|0|0|10.817|0.842|78.423|
|HullLocal|Numerical optimization|56.02|1,544.515|1/1|100.0%|3.552|15.332|1,533.219|9.600|0|0|0|0.454|0.004|1.238|
|RTR_TTS|Geometric|62.95|1,613.037|30/30|100.0%|0.030|15.701|1,570.105|23.083|0|0|0|7.517|0.020|12.313|
|JuniorCG|Sampling and search|66.00|1,643.256|1/1|100.0%|0.137|16.172|1,617.155|18.905|0|0|0|0.935|0.157|6.105|
|GuoStrategy|Sampling and search|74.66|1,728.980|1/1|100.0%|0.034|17.063|1,706.341|18.614|0|0|0|2.188|0.037|1.799|
|CaoNeighbor|Numerical optimization|82.34|1,805.035|1/1|100.0%|1.090|17.127|1,712.676|11.277|0|0|0|11.337|4.342|65.403|
|WadaPPR|Geometric|86.87|1,849.894|1/1|100.0%|0.030|18.141|1,814.113|21.016|0|0|0|7.026|2.69e-05|7.739|
|LIOM|Numerical optimization|89.23|1,873.195|1/1|100.0%|7.619|17.000|1,700.000|18.529|0|0|0|66.053|13.043|75.571|
|TEB|Sampling and search|97.80|1,958.102|30/30|100.0%|4.660|19.298|1,929.821|20.220|0|0|0|0.230|0.105|7.727|
|BetaPark|Geometric|99.56|1,975.468|1/1|100.0%|0.164|19.431|1,943.144|20.576|0|0|0|3.087|0.701|7.960|
|HA&#42;+CG|Sampling and search|105.67|2,035.984|1/1|100.0%|2.932|19.670|1,966.966|20.463|0|0|0|4.047|0.320|44.188|
|IPDDP|Numerical optimization|109.81|2,076.975|1/1|100.0%|0.984|19.961|1,996.057|8.800|0|0|0|19.965|1.702|50.450|
|VPF|Numerical optimization|129.29|2,269.818|1/1|100.0%|3.075|22.350|2,235.037|14.394|0|0|0|2.489|4.306|13.591|
|StateRoadmap|Sampling and search|138.24|2,358.340|1/1|100.0%|2.785|13.293|1,329.253|19.907|0|0|0|2.375|12.118|994.687|
|GearQP|Sampling and search|146.73|2,442.398|1/1|100.0%|4.603|22.934|2,293.396|12.993|0|0|0|25.116|17.796|93.097|
|BackCC|Sampling and search|149.11|2,465.962|1/1|100.0%|0.114|24.305|2,430.545|31.751|0|0|0|0.564|0.092|3.010|
|BiRRT_HC|Geometric|167.02|2,643.226|30/30|100.0%|0.035|25.889|2,588.885|43.737|0|0|0|1.059|0.314|9.231|
|GHATarget|Sampling and search|183.20|2,803.453|1/1|100.0%|1.905|26.089|2,608.941|15.821|0|0|0|23.162|12.452|143.078|
|CC_PRM|Geometric|186.01|2,831.263|30/30|100.0%|0.086|27.906|2,790.626|33.315|0|0|0|1.895|0.255|5.173|
|DirectMap|Sampling and search|211.51|3,083.725|1/1|100.0%|2.900|13.835|1,383.470|20.827|0|0|0|613.060|156.625|909.743|
|BiRRT_HCR|Geometric|245.57|3,420.867|30/30|100.0%|0.072|33.654|3,365.360|44.529|0|0|0|2.534|0.126|8.319|
|RITP|Numerical optimization|255.40|3,518.123|1/1|100.0%|0.343|35.008|3,500.759|15.534|0|0|0|1.293|0.352|0.184|
|ArtRef|Numerical optimization|297.10|3,930.936|1/1|100.0%|2.866|34.538|3,453.805|16.042|0|0|0|443.413|2.638|15.038|
|AntiY|Sampling and search|345.59|4,411.012|1/1|100.0%|0.068|12.038|1,203.790|19.422|0|0|0|558.343|173.109|2,456.348|
|PrAC|Sampling and search|363.71|4,590.338|1/1|100.0%|0.194|13.202|1,320.192|19.032|0|0|0|723.033|38.550|2,489.531|
|Sinusoid_RTR|Geometric|411.35|5,061.977|30/30|100.0%|0.609|49.724|4,972.374|69.651|0|0|0|2.652|0.004|17.296|
|LamirauxSmooth|Geometric|417.76|5,125.376|30/30|100.0%|0.244|50.228|5,022.798|94.498|0|0|0|0.278|0.057|7.745|
|HuaTunnel|Numerical optimization|586.72|6,798.002|1/1|100.0%|7.397|63.120|6,312.047|49.982|0|0|0|30.187|15.563|390.224|
|RRTStarConnect|Sampling and search|702.95|7,948.532|30/30|100.0%|0.034|14.971|1,497.112|22.916|0|2|0|149.200|259.864|6,019.440|
|IMPlanner|Sampling and search|754.09|8,454.752|1/1|100.0%|0.122|22.266|2,226.551|44.730|0|0|0|1,290.650|638.074|4,254.747|
|HJBA|Sampling and search|815.12|9,058.908|30/30|100.0%|22.702|17.264|1,726.448|26.362|0|1|0|103.066|139.574|7,063.457|
|LaumondRS|Geometric|1,336.37|14,218.831|30/30|100.0%|0.113|13.656|1,365.600|19.660|0|5|0|389.921|1,116.752|11,326.897|
|WGRRT|Sampling and search|1,600.77|16,836.206|30/30|100.0%|2.291|44.947|4,494.729|74.959|0|24|0|120.156|227.891|11,918.471|
|BL_Dijkstra|Sampling and search|—|—|1/1|100.0%|10.109|—|—|—|0|1|0|—|—|—|
|STC|Numerical optimization|—|—|0/1|0.0%|4.111|—|—|—|0|—|—|—|—|—|
|OSEHS|Sampling and search|—|—|0/1|0.0%|97.149|—|—|—|0|—|—|—|—|—|

[Case data](cases/Case03.mat) · [Plot data](figures/data/HA_CG_03_01.npz) · [Cost key](#cost-of-a-contact-free-execution) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-04)

### Case 04

**Angled · asymmetric mouth.** Two curbs bound an angled approach. The neighboring cars leave unequal clearance on the two sides of the entrance.

![Case 04. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-04.png)

**Case reference cost 1,042.326** · IndirectOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open contacts|Contact runs|Stalled|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|IndirectOCP|Numerical optimization|**0**|1,042.326|1/1|100.0%|1.459|10.201|1,020.072|20.239|0|0|0|0.348|0.045|1.621|
|SE2_NMPC|Numerical optimization|1.57|1,058.694|1/1|100.0%|5.945|10.004|1,000.393|21.223|0|0|0|7.939|3.864|25.276|
|HyperplaneOCP|Numerical optimization|2.03|1,063.460|1/1|100.0%|2.294|10.068|1,006.847|19.914|0|0|0|4.160|4.365|28.173|
|VPF|Numerical optimization|7.40|1,119.491|1/1|100.0%|1.043|10.619|1,061.926|17.017|0|0|0|4.418|4.763|31.367|
|STC|Numerical optimization|14.23|1,190.680|1/1|100.0%|1.488|10.226|1,022.602|21.230|0|0|0|17.110|22.239|107.500|
|AnytimePSRO|Numerical optimization|14.86|1,197.167|1/1|100.0%|1.923|10.195|1,019.492|19.844|0|0|0|5.918|28.906|123.008|
|H_OBCA|Numerical optimization|15.93|1,208.417|1/1|100.0%|2.649|11.919|1,191.873|14.556|0|0|0|0.643|0.047|1.299|
|TriangleArea|Numerical optimization|23.76|1,290.013|1/1|100.0%|1.583|10.022|1,002.162|21.205|0|0|0|3.879|36.452|226.315|
|ReducedSeed|Numerical optimization|24.30|1,295.642|1/1|100.0%|1.762|10.024|1,002.354|21.196|0|0|0|5.427|35.213|231.452|
|PointGap|Numerical optimization|26.97|1,323.439|1/1|100.0%|1.500|13.098|1,309.844|11.918|0|0|0|0.364|0.061|1.252|
|SuGlobal|Numerical optimization|29.20|1,346.693|1/1|100.0%|1.473|12.534|1,253.412|14.118|0|0|0|7.191|3.117|68.854|
|CubicSDO|Numerical optimization|30.06|1,355.646|1/1|100.0%|2.789|12.842|1,284.163|16.447|0|0|0|6.673|5.207|43.157|
|FanMSDF|Numerical optimization|32.31|1,379.127|1/1|100.0%|1.508|13.472|1,347.159|16.585|0|0|0|0.360|0.366|14.657|
|SigPark|Numerical optimization|39.03|1,449.183|1/1|100.0%|1.685|13.311|1,331.121|15.858|0|0|0|8.243|5.879|88.082|
|RTR_TTS|Geometric|39.43|1,453.334|30/30|100.0%|0.040|14.215|1,421.498|17.330|0|0|0|3.566|0.044|10.896|
|GHATarget|Sampling and search|41.86|1,478.622|1/1|100.0%|1.794|13.680|1,368.016|12.004|0|0|0|11.217|4.268|83.116|
|BOMP|Numerical optimization|47.69|1,539.427|1/1|100.0%|7.917|15.105|1,510.465|12.280|0|0|0|0.245|0.021|16.417|
|HullLocal|Numerical optimization|56.61|1,632.347|1/1|100.0%|2.125|16.214|1,621.423|9.249|0|0|0|0.380|0.031|1.264|
|GuoStrategy|Sampling and search|62.99|1,698.896|1/1|100.0%|0.020|16.710|1,670.996|18.833|0|0|0|7.974|4.80e-04|1.092|
|JuniorCG|Sampling and search|71.22|1,784.714|1/1|100.0%|0.064|17.589|1,758.885|20.004|0|0|0|0.206|0.193|5.426|
|HuaTunnel|Numerical optimization|76.68|1,841.617|1/1|100.0%|5.744|16.940|1,693.996|12.369|0|0|0|19.952|23.552|91.749|
|CaoNeighbor|Numerical optimization|79.76|1,873.656|1/1|100.0%|0.944|17.459|1,745.903|12.081|0|0|0|13.165|6.495|96.011|
|BetaPark|Geometric|86.76|1,946.634|1/1|100.0%|0.179|19.174|1,917.394|21.544|0|0|0|2.270|0.579|4.847|
|TEB|Sampling and search|91.73|1,998.447|30/30|100.0%|5.646|19.686|1,968.588|21.414|0|0|0|0.688|0.244|7.512|
|HA&#42;+CG|Sampling and search|93.29|2,014.751|1/1|100.0%|2.814|19.855|1,985.472|21.293|0|0|0|0.134|0.045|7.807|
|WadaPPR|Geometric|93.55|2,017.407|1/1|100.0%|0.025|19.874|1,987.415|22.508|0|0|0|6.148|7.64e-05|1.336|
|LIOM|Numerical optimization|104.25|2,128.915|1/1|100.0%|2.631|19.884|1,988.381|20.532|0|0|0|39.864|15.030|65.108|
|IPDDP|Numerical optimization|107.29|2,160.599|1/1|100.0%|1.903|20.372|2,037.200|10.467|0|0|0|23.571|10.497|78.865|
|BackCC|Sampling and search|142.05|2,522.966|1/1|100.0%|0.057|24.856|2,485.602|32.204|0|0|0|2.805|0.112|2.242|
|GearQP|Sampling and search|166.15|2,774.155|1/1|100.0%|2.917|25.723|2,572.259|14.107|0|0|0|25.724|27.567|134.498|
|BiRRT_HC|Geometric|202.10|3,148.912|30/30|100.0%|0.039|30.849|3,084.925|52.496|0|0|0|1.055|0.325|10.111|
|DirectMap|Sampling and search|220.70|3,342.768|1/1|100.0%|2.992|12.319|1,231.898|20.697|0|0|0|362.233|122.834|1,605.106|
|CC_PRM|Geometric|257.67|3,728.108|30/30|100.0%|0.149|36.790|3,678.970|42.002|0|0|0|1.723|0.334|5.079|
|ArtRef|Numerical optimization|296.81|4,136.031|1/1|100.0%|3.479|35.469|3,546.918|16.318|0|0|0|550.894|1.311|20.591|
|RITP|Numerical optimization|297.95|4,147.946|1/1|100.0%|0.066|41.278|4,127.830|18.098|0|0|0|1.625|0.148|0.245|
|BiRRT_HCR|Geometric|311.87|4,293.020|30/30|100.0%|0.120|42.298|4,229.826|51.053|0|0|0|2.775|0.216|9.149|
|StateRoadmap|Sampling and search|314.14|4,316.734|1/1|100.0%|2.096|12.550|1,255.038|21.183|0|0|0|481.762|941.147|1,617.603|
|Sinusoid_RTR|Geometric|372.00|4,919.783|30/30|100.0%|0.854|48.328|4,832.810|67.544|0|0|0|2.008|0.014|17.406|
|AntiY|Sampling and search|580.65|7,094.581|1/1|100.0%|0.022|12.517|1,251.660|20.289|0|0|0|820.278|14.919|4,987.435|
|IMPlanner|Sampling and search|825.88|9,650.648|1/1|100.0%|0.059|12.858|1,285.803|21.043|0|0|0|1,262.029|924.994|6,156.779|
|LamirauxSmooth|Geometric|906.91|10,495.332|30/30|100.0%|0.374|102.763|10,276.309|204.080|0|0|0|2.779|2.294|9.870|
|PrAC|Sampling and search|1,204.12|13,593.183|1/1|100.0%|0.023|13.537|1,353.652|19.840|0|0|0|990.732|1,545.631|9,683.328|
|BL_Dijkstra|Sampling and search|1,447.71|16,132.146|1/1|100.0%|8.299|20.820|2,082.035|28.547|0|0|0|159.628|28.813|13,833.123|
|HJBA|Sampling and search|1,451.81|16,174.954|30/30|100.0%|20.970|15.654|1,565.369|23.555|0|12|0|535.822|646.158|13,404.050|
|BicchiTangents|Sampling and search|1,485.32|16,524.248|1/1|100.0%|0.174|13.549|1,354.944|19.258|0|0|0|844.245|2,980.373|11,325.429|
|RRTStarConnect|Sampling and search|1,996.26|21,849.821|30/30|100.0%|0.043|21.106|2,110.639|34.019|0|3|0|503.395|728.237|18,473.531|
|WGRRT|Sampling and search|7,284.69|76,972.575|30/30|100.0%|2.056|47.361|4,736.116|83.828|0|23|0|1,530.890|2,388.175|68,233.566|
|LaumondRS|Geometric|9,132.88|96,236.679|30/30|100.0%|0.065|14.295|1,429.515|19.701|0|14|0|942.285|3,067.973|90,777.205|
|TDR_OBCA|Numerical optimization|—|—|1/1|100.0%|1.873|—|—|—|0|1|0|—|—|—|
|OSEHS|Sampling and search|—|—|1/1|100.0%|4.966|—|—|—|0|1|0|—|—|—|

[Case data](cases/Case04.mat) · [Plot data](figures/data/HA_CG_04_01.npz) · [Cost key](#cost-of-a-contact-free-execution) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-05)

### Case 05

**Irregular · four-car pocket.** Four parked vehicles form an irregular pocket. The planner must find a way into the opening while reserving room to align the body.

![Case 05. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-05.png)

**Case reference cost 955.183** · HyperplaneOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open contacts|Contact runs|Stalled|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|HyperplaneOCP|Numerical optimization|**0**|955.183|1/1|100.0%|2.427|9.116|911.604|18.197|0|0|0|0.084|0.051|25.247|
|IndirectOCP|Numerical optimization|0.92|964.008|1/1|100.0%|1.351|9.442|944.182|18.033|0|0|0|0.449|0.075|1.270|
|SE2_NMPC|Numerical optimization|5.52|1,007.943|1/1|100.0%|15.675|9.090|908.996|18.801|0|0|0|8.096|0.679|71.370|
|VPF|Numerical optimization|10.83|1,058.676|1/1|100.0%|1.672|10.160|1,015.984|17.304|0|0|0|0.557|0.381|24.450|
|AnytimePSRO|Numerical optimization|15.73|1,105.451|1/1|100.0%|1.401|10.107|1,010.686|15.760|0|0|0|9.636|8.300|61.070|
|H_OBCA|Numerical optimization|15.92|1,107.268|1/1|100.0%|2.768|10.907|1,090.720|13.748|0|0|0|0.874|0.128|1.798|
|TriangleArea|Numerical optimization|21.97|1,165.024|1/1|100.0%|2.004|9.897|989.714|19.940|0|0|0|15.905|27.880|111.585|
|PointGap|Numerical optimization|24.57|1,189.903|1/1|100.0%|1.666|11.760|1,175.980|12.195|0|0|0|0.430|0.068|1.230|
|ReducedSeed|Numerical optimization|31.23|1,253.490|1/1|100.0%|1.915|9.909|990.896|20.095|0|0|0|20.129|47.649|174.720|
|CubicSDO|Numerical optimization|36.07|1,299.719|1/1|100.0%|2.540|12.568|1,256.753|17.171|0|0|0|0.258|1.259|24.279|
|SuGlobal|Numerical optimization|36.64|1,305.128|1/1|100.0%|1.626|12.151|1,215.075|14.190|0|0|0|7.290|3.988|64.586|
|GHATarget|Sampling and search|42.33|1,359.491|1/1|100.0%|1.941|12.630|1,263.033|11.467|0|0|0|9.559|4.933|70.499|
|SigPark|Numerical optimization|45.57|1,390.501|1/1|100.0%|2.151|12.794|1,279.436|16.027|0|0|0|8.944|5.565|80.529|
|STC|Numerical optimization|48.10|1,414.610|1/1|100.0%|1.716|12.524|1,252.429|23.710|0|0|0|23.505|28.612|86.354|
|HullLocal|Numerical optimization|51.38|1,445.960|1/1|100.0%|2.093|14.334|1,433.408|10.706|0|0|0|0.506|0.058|1.282|
|BOMP|Numerical optimization|53.14|1,462.797|1/1|100.0%|7.694|14.284|1,428.395|11.621|0|0|0|0.303|0.028|22.450|
|FanMSDF|Numerical optimization|68.90|1,613.323|1/1|100.0%|2.313|15.900|1,589.997|14.112|0|0|0|0.784|0.410|8.020|
|GearQP|Sampling and search|76.44|1,685.319|1/1|100.0%|3.755|15.697|1,569.711|11.378|0|0|0|11.528|7.915|84.788|
|TDR_OBCA|Numerical optimization|80.17|1,720.950|1/1|100.0%|1.900|15.635|1,563.476|19.393|0|0|0|11.700|9.084|117.299|
|GuoStrategy|Sampling and search|83.55|1,753.196|1/1|100.0%|0.022|17.311|1,731.094|18.296|0|0|0|2.459|0.048|1.299|
|JuniorCG|Sampling and search|85.34|1,770.291|1/1|100.0%|0.223|17.354|1,735.370|20.533|0|0|0|1.516|0.257|12.616|
|WadaPPR|Geometric|103.61|1,944.812|1/1|100.0%|0.018|18.870|1,887.009|20.760|0|0|0|2.232|0.092|34.720|
|CaoNeighbor|Numerical optimization|103.84|1,947.030|1/1|100.0%|1.020|18.425|1,842.498|11.072|0|0|0|12.024|6.940|74.497|
|BackCC|Sampling and search|105.04|1,958.538|1/1|100.0%|0.222|19.377|1,937.717|17.738|0|0|0|1.648|0.104|1.331|
|BicchiTangents|Sampling and search|127.97|2,177.554|1/1|100.0%|0.169|12.939|1,293.949|18.878|0|0|0|27.534|163.553|673.641|
|BetaPark|Geometric|129.17|2,188.980|1/1|100.0%|0.625|21.516|2,151.630|20.903|0|0|0|3.234|0.723|12.491|
|IPDDP|Numerical optimization|131.63|2,212.449|1/1|100.0%|0.751|20.816|2,081.592|19.534|0|0|0|15.061|9.705|86.557|
|HuaTunnel|Numerical optimization|136.76|2,261.516|1/1|100.0%|6.629|21.181|2,118.100|18.214|0|0|0|15.952|8.427|100.823|
|TEB|Sampling and search|138.77|2,280.683|30/30|100.0%|5.981|22.534|2,253.362|21.001|0|0|0|0.814|0.316|5.189|
|RITP|Numerical optimization|150.79|2,395.485|1/1|100.0%|0.230|23.832|2,383.175|11.689|0|0|0|0.229|2.65e-04|0.392|
|HA&#42;+CG|Sampling and search|153.07|2,417.272|1/1|100.0%|1.677|23.737|2,373.680|22.195|0|0|0|0.305|0.081|21.011|
|StateRoadmap|Sampling and search|163.33|2,515.306|1/1|100.0%|1.015|12.763|1,276.318|19.657|0|0|0|25.910|47.464|1,145.957|
|AntiY|Sampling and search|168.00|2,559.890|1/1|100.0%|0.032|12.226|1,222.560|19.638|0|0|0|13.025|0.215|1,304.452|
|BiRRT_HC|Geometric|183.49|2,707.804|30/30|100.0%|0.037|26.559|2,655.869|41.933|0|0|0|0.395|0.061|9.546|
|DirectMap|Sampling and search|212.74|2,987.223|1/1|100.0%|1.058|15.165|1,516.459|26.759|0|0|0|588.443|102.961|752.601|
|LIOM|Numerical optimization|222.85|3,083.831|1/1|100.0%|7.452|28.970|2,897.036|24.231|0|0|0|24.820|14.203|123.541|
|PrAC|Sampling and search|278.46|3,614.979|1/1|100.0%|0.064|12.688|1,268.836|20.241|0|0|0|31.331|0.955|2,293.616|
|OSEHS|Sampling and search|282.94|3,657.819|1/1|100.0%|0.117|12.767|1,276.689|19.698|0|0|0|59.960|166.119|2,135.354|
|ArtRef|Numerical optimization|288.03|3,706.366|1/1|100.0%|3.324|36.727|3,672.701|14.607|0|0|0|0.643|0.262|18.153|
|IMPlanner|Sampling and search|297.24|3,794.378|1/1|100.0%|0.079|17.387|1,738.725|27.867|0|0|0|269.357|156.341|1,602.088|
|BiRRT_HCR|Geometric|303.30|3,852.216|30/30|100.0%|0.095|37.915|3,791.524|48.344|0|0|0|3.002|0.068|9.278|
|CC_PRM|Geometric|313.26|3,947.416|30/30|100.0%|0.329|38.909|3,890.889|49.264|0|0|0|1.551|0.223|5.489|
|HJBA|Sampling and search|480.52|5,545.044|30/30|100.0%|20.729|16.531|1,653.095|26.936|0|3|0|99.427|261.385|3,504.201|
|LaumondRS|Geometric|530.17|6,019.296|30/30|100.0%|0.241|13.399|1,339.942|19.685|0|0|0|81.521|223.929|4,354.219|
|LamirauxSmooth|Geometric|619.31|6,870.757|30/30|100.0%|0.519|67.275|6,727.543|130.264|0|0|0|0.643|0.052|12.254|
|RRTStarConnect|Sampling and search|703.93|7,679.033|30/30|100.0%|0.048|16.687|1,668.720|27.500|0|4|0|71.682|218.128|5,693.003|
|BL_Dijkstra|Sampling and search|875.79|9,320.535|1/1|100.0%|16.701|13.074|1,307.370|19.681|0|0|0|708.088|189.521|7,095.875|
|Sinusoid_RTR|Geometric|1,253.61|12,929.469|8/30|26.7%|5.036|123.897|12,389.716|337.267|0|0|0|1.747|2.209|198.530|
|WGRRT|Sampling and search|1,516.15|15,437.181|30/30|100.0%|2.646|42.580|4,258.021|75.513|0|18|0|551.257|802.449|9,749.941|
|RTR_TTS|Geometric|2,278.25|22,716.588|27/30|90.0%|2.000|224.674|22,467.384|211.149|0|0|0|1.240|0.062|36.752|

[Case data](cases/Case05.mat) · [Plot data](figures/data/HA_CG_05_01.npz) · [Cost key](#cost-of-a-contact-free-execution) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-06)

### Case 06

**Twin pillars · staggered bay entrance.** Two staggered pillars constrain the entrance between parked cars. The vehicle must clear both pillars before it settles against the back wall.

![Case 06. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-06.png)

**Case reference cost 1,063.905** · SE2_NMPC, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open contacts|Contact runs|Stalled|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|SE2_NMPC|Numerical optimization|**0**|1,063.905|1/1|100.0%|9.242|10.293|1,029.280|20.550|0|0|0|2.588|3.533|7.955|
|HyperplaneOCP|Numerical optimization|0.85|1,072.925|1/1|100.0%|10.445|10.333|1,033.333|18.656|0|0|0|0.576|0.021|20.339|
|H_OBCA|Numerical optimization|15.40|1,227.758|1/1|100.0%|6.631|12.109|1,210.876|14.039|0|0|0|1.215|0.059|1.569|
|AnytimePSRO|Numerical optimization|20.38|1,280.705|1/1|100.0%|5.289|11.924|1,192.387|16.266|0|0|0|8.517|1.061|62.474|
|ReducedSeed|Numerical optimization|23.44|1,313.338|1/1|100.0%|5.461|11.827|1,182.748|32.267|0|0|0|5.671|0.778|91.873|
|TriangleArea|Numerical optimization|23.54|1,314.307|1/1|100.0%|6.420|11.860|1,186.012|32.047|0|0|0|4.177|0.904|91.166|
|PointGap|Numerical optimization|26.05|1,341.033|1/1|100.0%|4.918|13.271|1,327.123|11.866|0|0|0|0.421|0.039|1.584|
|SuGlobal|Numerical optimization|43.13|1,522.808|1/1|100.0%|4.675|14.375|1,437.524|19.126|0|0|0|5.329|2.172|58.656|
|CubicSDO|Numerical optimization|51.14|1,608.026|1/1|100.0%|6.199|14.968|1,496.772|25.510|0|0|0|0.613|2.967|82.163|
|HullLocal|Numerical optimization|52.74|1,625.004|1/1|100.0%|7.247|16.125|1,612.535|10.310|0|0|0|0.474|0.030|1.654|
|SigPark|Numerical optimization|56.86|1,668.834|1/1|100.0%|6.593|15.055|1,505.517|24.368|0|0|0|1.661|2.926|134.361|
|RTR_TTS|Geometric|66.26|1,768.820|30/30|100.0%|0.032|17.250|1,724.979|23.955|0|0|0|6.720|2.67e-08|13.167|
|FanMSDF|Numerical optimization|72.49|1,835.160|1/1|100.0%|4.816|17.869|1,786.906|22.578|0|0|0|0.269|0.055|25.351|
|GuoStrategy|Sampling and search|76.10|1,873.513|1/1|100.0%|0.037|18.483|1,848.285|20.217|0|0|0|0.229|0.006|4.777|
|BicchiTangents|Sampling and search|88.51|2,005.567|1/1|100.0%|0.185|13.902|1,390.171|21.155|0|0|0|32.189|79.889|482.163|
|JuniorCG|Sampling and search|91.05|2,032.569|1/1|100.0%|2.886|19.981|1,998.137|27.258|0|0|0|2.205|0.306|4.663|
|HuaTunnel|Numerical optimization|94.29|2,067.073|1/1|100.0%|10.450|19.285|1,928.502|20.039|0|0|0|9.114|0.291|109.126|
|WadaPPR|Geometric|99.09|2,118.145|1/1|100.0%|0.148|20.706|2,070.572|23.539|0|0|0|0.414|2.05e-04|23.619|
|GearQP|Sampling and search|103.97|2,170.022|1/1|100.0%|5.150|20.272|2,027.162|18.240|0|0|0|7.453|3.398|113.769|
|TDR_OBCA|Numerical optimization|114.64|2,283.557|1/1|100.0%|6.155|20.830|2,083.034|19.259|0|0|0|15.438|3.692|162.133|
|CaoNeighbor|Numerical optimization|120.58|2,346.736|1/1|100.0%|3.941|22.389|2,238.920|15.899|0|0|0|7.633|1.323|82.960|
|VPF|Numerical optimization|146.36|2,620.986|1/1|100.0%|7.653|25.359|2,535.949|32.975|0|0|0|0.970|1.213|49.879|
|IPDDP|Numerical optimization|152.29|2,684.079|1/1|100.0%|3.915|25.576|2,557.579|19.442|0|0|0|13.067|0.174|93.818|
|GHATarget|Sampling and search|152.97|2,691.399|1/1|100.0%|2.333|25.620|2,561.999|11.533|0|0|0|5.560|1.431|110.875|
|HA&#42;+CG|Sampling and search|162.70|2,794.843|1/1|100.0%|4.379|27.532|2,753.174|30.963|0|0|0|1.402|0.155|9.150|
|BetaPark|Geometric|170.98|2,882.989|1/1|100.0%|4.874|28.441|2,844.095|28.865|0|0|0|4.275|0.678|5.077|
|TEB|Sampling and search|176.34|2,940.019|30/30|100.0%|10.173|29.001|2,900.106|28.777|0|0|0|3.398|0.497|7.241|
|LIOM|Numerical optimization|192.28|3,109.576|1/1|100.0%|5.716|29.335|2,933.460|29.027|0|0|0|40.965|6.143|99.982|
|BackCC|Sampling and search|193.96|3,127.471|1/1|100.0%|2.921|30.908|3,090.757|32.976|0|0|0|1.084|0.093|2.562|
|RITP|Numerical optimization|196.94|3,159.160|1/1|100.0%|2.944|31.394|3,139.448|18.285|0|0|0|0.260|0.197|0.970|
|StateRoadmap|Sampling and search|210.95|3,308.199|1/1|100.0%|2.142|14.435|1,443.483|21.090|0|0|0|126.901|57.382|1,659.343|
|BiRRT_HC|Geometric|231.07|3,522.242|30/30|100.0%|0.044|34.443|3,444.265|59.202|0|0|0|1.695|0.441|16.638|
|CC_PRM|Geometric|244.45|3,664.606|30/30|100.0%|0.146|36.095|3,609.479|45.487|0|0|0|1.976|0.261|7.403|
|BiRRT_HCR|Geometric|305.95|4,318.962|30/30|100.0%|0.100|42.471|4,247.146|57.493|0|0|0|2.115|0.094|12.113|
|ArtRef|Numerical optimization|324.52|4,516.464|1/1|100.0%|6.172|44.642|4,464.218|19.536|0|0|0|0.854|3.152|28.704|
|DirectMap|Sampling and search|502.61|6,411.250|1/1|100.0%|1.946|14.231|1,423.082|21.122|0|0|0|790.504|110.336|4,066.207|
|PrAC|Sampling and search|537.75|6,785.071|1/1|100.0%|0.150|18.272|1,827.159|28.803|0|0|0|34.091|122.043|4,772.976|
|LaumondRS|Geometric|541.27|6,822.516|30/30|100.0%|3.044|18.257|1,825.676|28.887|0|5|0|26.775|32.032|4,909.146|
|BL_Dijkstra|Sampling and search|583.03|7,266.751|1/1|100.0%|17.155|14.381|1,438.135|20.813|0|0|0|655.706|15.159|5,136.938|
|LamirauxSmooth|Geometric|668.37|8,174.752|30/30|100.0%|3.707|80.054|8,005.357|154.497|0|0|0|2.815|0.055|12.029|
|Sinusoid_RTR|Geometric|762.12|9,172.119|13/30|43.3%|3.897|89.918|8,991.776|138.221|0|0|0|4.778|0.257|37.087|
|RRTStarConnect|Sampling and search|992.27|11,620.757|30/30|100.0%|0.054|23.781|2,378.126|38.116|0|4|0|245.947|221.569|8,736.999|
|AntiY|Sampling and search|1,840.88|20,649.145|1/1|100.0%|0.154|31.491|3,149.067|44.478|0|0|0|4.818|1.87e-05|17,450.782|
|IMPlanner|Sampling and search|1,986.56|22,199.048|1/1|100.0%|0.133|24.854|2,485.362|49.510|0|0|0|626.647|352.738|18,684.790|
|HJBA|Sampling and search|2,008.37|22,431.023|30/30|100.0%|22.531|21.838|2,183.835|35.103|0|25|0|596.679|1,720.618|17,894.788|
|WGRRT|Sampling and search|2,029.30|22,653.692|30/30|100.0%|2.593|46.212|4,621.211|79.473|0|22|0|183.592|677.461|17,091.955|
|BOMP|Numerical optimization|—|—|1/1|100.0%|14.788|—|—|—|0|1|0|—|—|—|
|IndirectOCP|Numerical optimization|—|—|0/1|0.0%|6.814|—|—|—|0|—|—|—|—|—|
|STC|Numerical optimization|—|—|0/1|0.0%|23.175|—|—|—|0|—|—|—|—|—|
|OSEHS|Sampling and search|—|—|0/1|0.0%|97.124|—|—|—|0|—|—|—|—|—|

[Case data](cases/Case06.mat) · [Plot data](figures/data/HA_CG_06_01.npz) · [Cost key](#cost-of-a-contact-free-execution) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-07)

### Case 07

**End bay · wall and side row.** A wall and a row of vehicles border an end bay. This local layout retains five parked vehicles and one wall from TPCAP case 17.

![Case 07. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-07.png)

**Case reference cost 896.370** · IndirectOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open contacts|Contact runs|Stalled|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|IndirectOCP|Numerical optimization|**0**|896.370|1/1|100.0%|1.390|8.779|877.879|16.593|0|0|0|0.356|0.011|1.531|
|HyperplaneOCP|Numerical optimization|6.02|950.313|1/1|100.0%|2.689|8.665|866.490|16.448|0|0|0|2.911|1.497|62.966|
|SE2_NMPC|Numerical optimization|7.26|961.465|1/1|100.0%|4.591|8.637|863.714|16.994|0|0|0|5.227|11.738|63.792|
|ReducedSeed|Numerical optimization|7.90|967.170|1/1|100.0%|2.874|8.677|867.725|16.890|0|0|0|12.558|16.920|53.077|
|TriangleArea|Numerical optimization|7.90|967.181|1/1|100.0%|3.194|8.677|867.725|16.890|0|0|0|12.553|16.917|53.096|
|AnytimePSRO|Numerical optimization|12.74|1,010.589|1/1|100.0%|2.190|8.813|881.291|16.349|0|0|0|25.297|1.820|85.832|
|VPF|Numerical optimization|16.12|1,040.902|1/1|100.0%|3.680|9.389|938.937|14.348|0|0|0|2.426|8.728|76.463|
|H_OBCA|Numerical optimization|19.31|1,069.467|1/1|100.0%|3.715|10.547|1,054.661|12.212|0|0|0|0.588|0.033|1.973|
|PointGap|Numerical optimization|26.27|1,131.864|1/1|100.0%|1.678|11.191|1,119.109|11.105|0|0|0|0.381|0.003|1.267|
|CubicSDO|Numerical optimization|30.27|1,167.680|1/1|100.0%|2.739|11.106|1,110.576|13.718|0|0|0|0.504|1.968|40.914|
|FanMSDF|Numerical optimization|30.65|1,171.099|1/1|100.0%|1.750|11.149|1,114.900|15.047|0|0|0|0.313|0.003|40.836|
|SuGlobal|Numerical optimization|33.69|1,198.335|1/1|100.0%|2.245|11.258|1,125.762|12.821|0|0|0|2.160|0.256|57.337|
|BackCC|Sampling and search|36.32|1,221.928|1/1|100.0%|0.043|12.033|1,203.268|15.613|0|0|0|0.104|0.010|2.932|
|SigPark|Numerical optimization|37.59|1,233.300|1/1|100.0%|2.215|11.476|1,147.574|13.301|0|0|0|2.505|0.810|69.109|
|GHATarget|Sampling and search|48.52|1,331.291|1/1|100.0%|2.439|12.505|1,250.537|12.129|0|0|0|6.705|0.418|61.502|
|BOMP|Numerical optimization|50.19|1,346.296|1/1|100.0%|8.319|13.272|1,327.153|11.586|0|0|0|0.265|0.037|7.255|
|JuniorCG|Sampling and search|50.22|1,346.507|1/1|100.0%|0.050|13.156|1,315.643|16.907|0|0|0|3.949|0.528|9.480|
|HullLocal|Numerical optimization|53.22|1,373.440|1/1|100.0%|2.448|13.618|1,361.819|9.867|0|0|0|0.429|0.001|1.324|
|BiRRT_HC|Geometric|55.20|1,391.178|30/30|100.0%|0.025|13.649|1,364.876|22.696|0|0|0|1.120|0.285|2.201|
|GuoStrategy|Sampling and search|60.20|1,435.970|1/1|100.0%|0.024|14.179|1,417.933|17.025|0|0|0|0.115|0.005|0.892|
|GearQP|Sampling and search|69.71|1,521.230|1/1|100.0%|3.420|14.535|1,453.499|10.919|0|0|0|3.908|1.026|51.878|
|TEB|Sampling and search|72.19|1,543.488|30/30|100.0%|8.005|15.134|1,513.433|17.457|0|0|0|3.207|0.509|8.881|
|TDR_OBCA|Numerical optimization|75.50|1,573.144|1/1|100.0%|16.365|13.688|1,368.751|24.075|0|0|0|12.189|0.703|167.425|
|HA&#42;+CG|Sampling and search|76.05|1,578.072|1/1|100.0%|2.879|15.342|1,534.237|17.719|0|0|0|2.830|0.399|22.887|
|BetaPark|Geometric|77.31|1,589.382|1/1|100.0%|0.070|15.536|1,553.589|17.892|0|0|0|4.411|0.757|12.733|
|CaoNeighbor|Numerical optimization|78.92|1,603.803|1/1|100.0%|1.004|15.429|1,542.939|10.245|0|0|0|4.470|1.042|45.107|
|WadaPPR|Geometric|88.09|1,685.998|1/1|100.0%|0.011|16.498|1,649.792|19.608|0|0|0|1.156|0.014|15.428|
|IPDDP|Numerical optimization|111.14|1,892.569|1/1|100.0%|0.379|17.802|1,780.227|9.509|0|0|0|37.601|8.962|56.270|
|HuaTunnel|Numerical optimization|112.16|1,901.725|1/1|100.0%|6.089|18.123|1,812.337|17.771|0|0|0|4.713|0.761|66.143|
|RITP|Numerical optimization|121.56|1,986.040|1/1|100.0%|0.059|19.737|1,973.721|11.466|0|0|0|0.232|0.191|0.429|
|STC|Numerical optimization|154.93|2,285.119|1/1|100.0%|1.707|21.134|2,113.365|28.465|0|0|0|24.376|18.404|100.509|
|IMPlanner|Sampling and search|162.95|2,357.028|1/1|100.0%|0.055|17.878|1,787.763|31.940|0|0|0|17.713|8.323|511.289|
|CC_PRM|Geometric|194.65|2,641.133|30/30|100.0%|0.109|26.000|2,599.983|32.480|0|0|0|2.595|0.348|5.727|
|LaumondRS|Geometric|198.25|2,673.435|30/30|100.0%|0.053|12.221|1,222.131|17.755|0|0|0|54.845|0.807|1,377.897|
|DirectMap|Sampling and search|199.61|2,685.596|1/1|100.0%|2.352|21.032|2,103.179|34.306|0|0|0|349.799|147.437|50.876|
|RTR_TTS|Geometric|209.73|2,776.297|30/30|100.0%|0.025|27.306|2,730.640|26.476|0|0|0|6.084|3.23e-10|13.097|
|BicchiTangents|Sampling and search|245.89|3,100.456|1/1|100.0%|0.181|14.977|1,497.689|25.086|0|0|0|82.462|69.247|1,425.971|
|ArtRef|Numerical optimization|251.40|3,149.886|1/1|100.0%|2.893|31.244|3,124.362|13.994|0|0|0|0.354|3.055|8.121|
|PrAC|Sampling and search|283.01|3,433.156|1/1|100.0%|0.085|25.965|2,596.452|46.080|0|0|0|15.355|8.969|766.300|
|StateRoadmap|Sampling and search|334.33|3,893.239|1/1|100.0%|2.044|17.072|1,707.218|27.233|0|0|0|67.776|33.199|2,057.813|
|OSEHS|Sampling and search|367.89|4,194.055|1/1|100.0%|0.214|21.039|2,103.859|33.531|0|0|0|126.463|573.636|1,356.567|
|BiRRT_HCR|Geometric|375.90|4,265.803|30/30|100.0%|0.196|41.979|4,197.943|55.882|0|0|0|2.603|0.096|9.280|
|HJBA|Sampling and search|398.96|4,472.568|30/30|100.0%|20.883|18.811|1,881.071|29.188|0|0|0|464.806|155.415|1,942.088|
|RRTStarConnect|Sampling and search|506.27|5,434.420|30/30|100.0%|0.053|21.938|2,193.807|35.121|0|4|0|56.671|62.551|3,086.270|
|Sinusoid_RTR|Geometric|613.42|6,394.880|30/30|100.0%|1.037|62.634|6,263.435|92.142|0|0|0|17.022|2.62e-05|22.280|
|LamirauxSmooth|Geometric|681.46|7,004.765|30/30|100.0%|0.280|68.659|6,865.917|131.209|0|0|0|0.200|0.335|7.105|
|WGRRT|Sampling and search|790.10|7,978.604|30/30|100.0%|2.711|26.242|2,624.189|43.520|0|2|0|186.428|176.557|4,947.911|
|LIOM|Numerical optimization|880.12|8,785.500|1/1|100.0%|15.199|71.305|7,130.480|146.435|0|0|0|111.205|57.343|1,340.036|
|AntiY|Sampling and search|5,852.40|53,355.549|1/1|100.0%|0.027|17.223|1,722.330|25.928|0|0|0|154.344|135.340|51,317.608|
|BL_Dijkstra|Sampling and search|—|—|1/1|100.0%|23.581|—|—|—|0|1|0|—|—|—|

[Case data](cases/Case07.mat) · [Plot data](figures/data/HA_CG_07_01.npz) · [Cost key](#cost-of-a-contact-free-execution) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-08)

### Case 08

**Post enclosure · protected parking pocket.** Six separate posts surround the pocket. The gaps remain open, so the path of a vehicle corner matters as much as the rear-axle path.

![Case 08. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-08.png)

**Case reference cost 1,342.498** · IndirectOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open contacts|Contact runs|Stalled|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|IndirectOCP|Numerical optimization|**0**|1,342.498|1/1|100.0%|2.283|13.043|1,304.254|33.336|0|0|0|1.321|0.085|3.502|
|SE2_NMPC|Numerical optimization|4.23|1,399.344|1/1|100.0%|10.212|12.366|1,236.619|33.219|0|0|0|4.837|11.918|112.751|
|HyperplaneOCP|Numerical optimization|15.53|1,550.976|1/1|100.0%|5.073|12.429|1,242.913|31.971|0|0|0|7.410|12.514|256.168|
|VPF|Numerical optimization|24.45|1,670.792|1/1|100.0%|2.608|15.906|1,590.623|29.574|0|0|0|2.802|8.405|39.387|
|ReducedSeed|Numerical optimization|31.44|1,764.544|1/1|100.0%|2.648|14.508|1,450.828|35.380|0|0|0|5.973|45.200|227.163|
|AnytimePSRO|Numerical optimization|31.75|1,768.700|1/1|100.0%|2.527|14.586|1,458.628|32.372|0|0|0|13.197|50.684|213.820|
|PointGap|Numerical optimization|32.13|1,773.901|1/1|100.0%|4.042|17.484|1,748.383|19.052|0|0|0|2.817|0.426|3.224|
|FanMSDF|Numerical optimization|36.91|1,838.043|1/1|100.0%|2.737|17.895|1,789.515|30.447|0|0|0|2.295|0.680|15.106|
|STC|Numerical optimization|36.95|1,838.546|1/1|100.0%|2.284|14.537|1,453.698|35.699|0|0|0|5.271|69.612|274.266|
|TriangleArea|Numerical optimization|37.08|1,840.357|1/1|100.0%|5.523|14.545|1,454.465|35.456|0|0|0|18.852|50.166|281.417|
|CubicSDO|Numerical optimization|39.96|1,878.919|1/1|100.0%|5.938|18.400|1,840.006|28.530|0|0|0|2.225|2.124|6.036|
|GHATarget|Sampling and search|42.32|1,910.681|1/1|100.0%|2.247|17.355|1,735.533|14.858|0|0|0|7.376|0.830|152.083|
|BOMP|Numerical optimization|44.62|1,941.543|1/1|100.0%|10.956|18.548|1,854.811|24.675|0|0|0|0.768|0.238|61.050|
|HullLocal|Numerical optimization|47.40|1,978.850|1/1|100.0%|15.804|19.579|1,957.866|17.298|0|0|0|0.654|0.087|2.945|
|SuGlobal|Numerical optimization|54.88|2,079.264|1/1|100.0%|2.423|18.814|1,881.354|27.371|0|0|0|3.546|0.939|166.053|
|SigPark|Numerical optimization|56.49|2,100.867|1/1|100.0%|5.566|19.105|1,910.468|27.926|0|0|0|7.254|4.302|150.916|
|JuniorCG|Sampling and search|61.06|2,162.191|1/1|100.0%|0.182|21.158|2,115.824|33.958|0|0|0|1.574|0.597|10.237|
|WadaPPR|Geometric|64.79|2,212.274|1/1|100.0%|0.021|21.699|2,169.943|29.892|0|0|0|0.186|0.017|12.234|
|LIOM|Numerical optimization|70.15|2,284.245|1/1|100.0%|6.375|21.163|2,116.260|32.232|0|0|0|38.175|11.560|86.019|
|TEB|Sampling and search|82.70|2,452.738|30/30|100.0%|8.223|23.973|2,397.272|35.932|0|0|0|0.697|0.412|18.425|
|BetaPark|Geometric|84.20|2,472.848|1/1|100.0%|0.234|24.241|2,424.071|36.108|0|0|0|1.419|0.583|10.668|
|HA&#42;+CG|Sampling and search|89.23|2,540.419|1/1|100.0%|1.864|24.556|2,455.609|36.352|0|0|0|2.628|0.410|45.420|
|GuoStrategy|Sampling and search|103.81|2,736.212|1/1|100.0%|0.278|26.866|2,686.603|36.535|0|0|0|1.142|0.011|11.921|
|CaoNeighbor|Numerical optimization|105.02|2,752.341|1/1|100.0%|1.491|25.512|2,551.162|24.658|0|0|0|10.766|4.445|161.311|
|IPDDP|Numerical optimization|132.95|3,127.295|1/1|100.0%|1.073|29.504|2,950.378|23.697|0|0|0|7.538|7.566|138.116|
|HuaTunnel|Numerical optimization|134.64|3,150.073|1/1|100.0%|9.677|29.096|2,909.627|37.480|0|0|0|9.648|3.782|189.536|
|BiRRT_HC|Geometric|141.15|3,237.461|30/30|100.0%|0.033|31.672|3,167.171|52.351|0|0|0|2.182|1.680|14.077|
|TDR_OBCA|Numerical optimization|146.43|3,308.315|1/1|100.0%|6.502|24.028|2,402.827|27.483|0|0|0|25.292|90.016|762.697|
|BackCC|Sampling and search|152.43|3,388.911|1/1|100.0%|0.178|33.366|3,336.618|47.289|0|0|0|1.634|0.118|3.252|
|BicchiTangents|Sampling and search|158.40|3,469.029|1/1|100.0%|0.222|16.647|1,664.737|29.159|0|0|0|156.740|140.168|1,478.226|
|CC_PRM|Geometric|174.44|3,684.356|30/30|100.0%|0.110|36.281|3,628.148|47.696|0|0|0|1.999|0.453|6.061|
|RTR_TTS|Geometric|192.92|3,932.457|30/30|100.0%|0.046|39.040|3,904.048|17.808|0|0|0|4.888|1.17e-10|5.713|
|BiRRT_HCR|Geometric|234.58|4,491.697|30/30|100.0%|0.077|44.184|4,418.362|60.224|0|0|0|2.761|0.327|10.022|
|RITP|Numerical optimization|256.12|4,780.970|1/1|100.0%|0.192|47.509|4,750.854|29.391|0|0|0|0.264|0.054|0.406|
|DirectMap|Sampling and search|267.19|4,929.561|1/1|100.0%|2.657|22.265|2,226.462|37.932|0|0|0|601.583|158.929|1,904.653|
|ArtRef|Numerical optimization|287.11|5,196.984|1/1|100.0%|3.066|51.335|5,133.547|30.497|0|0|0|4.616|0.885|27.439|
|GearQP|Sampling and search|305.06|5,437.863|1/1|100.0%|2.019|50.308|5,030.826|28.204|0|0|0|32.940|13.485|332.408|
|HJBA|Sampling and search|355.57|6,116.044|30/30|100.0%|24.382|26.199|2,619.897|45.278|0|8|0|183.765|178.816|3,088.288|
|LamirauxSmooth|Geometric|409.07|6,834.299|30/30|100.0%|0.412|66.753|6,675.343|120.282|0|0|0|7.583|1.38e-04|31.090|
|IMPlanner|Sampling and search|605.68|9,473.754|1/1|100.0%|0.045|22.830|2,282.971|42.237|0|0|0|358.857|384.442|6,405.245|
|PrAC|Sampling and search|615.02|9,599.152|1/1|100.0%|0.059|27.744|2,774.397|47.924|0|0|0|521.435|125.516|6,129.879|
|Sinusoid_RTR|Geometric|663.83|10,254.466|6/30|20.0%|2.070|100.335|10,033.477|173.853|0|0|0|1.283|2.855|42.997|
|AntiY|Sampling and search|698.22|10,716.059|1/1|100.0%|0.028|20.104|2,010.432|35.143|0|0|0|226.823|196.220|8,247.441|
|StateRoadmap|Sampling and search|773.22|11,722.902|1/1|100.0%|3.638|18.445|1,844.496|29.927|0|0|0|705.814|752.517|8,390.146|
|OSEHS|Sampling and search|1,794.94|25,439.511|1/1|100.0%|10.970|18.316|1,831.562|28.180|0|0|0|436.823|2,479.524|20,663.423|
|LaumondRS|Geometric|3,825.57|52,700.753|30/30|100.0%|0.195|19.221|1,922.084|28.492|0|0|0|1,356.026|3,004.841|46,389.310|
|RRTStarConnect|Sampling and search|4,212.40|57,893.823|30/30|100.0%|0.064|26.583|2,658.273|44.344|0|3|0|1,182.473|2,251.105|51,757.629|
|WGRRT|Sampling and search|8,268.52|112,347.161|30/30|100.0%|0.117|32.200|3,219.974|51.625|0|4|0|2,306.480|3,550.902|103,218.179|
|H_OBCA|Numerical optimization|—|—|1/1|100.0%|4.420|—|—|—|0|1|0|—|—|—|
|BL_Dijkstra|Sampling and search|—|—|1/1|100.0%|11.790|—|—|—|0|1|0|—|—|—|

[Case data](cases/Case08.mat) · [Plot data](figures/data/HA_CG_08_01.npz) · [Cost key](#cost-of-a-contact-free-execution) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-09)

### Case 09

**Pillar choice · two-sided parking approach.** A pillar interrupts the approach to a curbside slot. The open apron allows approaches on either side of the pillar.

![Case 09. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-09.png)

**Case reference cost 1,497.302** · HyperplaneOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open contacts|Contact runs|Stalled|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|HyperplaneOCP|Numerical optimization|**0**|1,497.302|1/1|100.0%|56.303|14.535|1,453.467|28.520|0|0|0|0.375|2.320|12.619|
|HullLocal|Numerical optimization|13.33|1,696.953|1/1|100.0%|37.272|16.841|1,684.050|10.751|0|0|0|0.419|0.073|1.660|
|VPF|Numerical optimization|58.97|2,380.281|1/1|100.0%|11.255|22.838|2,283.831|42.054|0|0|0|4.903|2.401|47.092|
|CubicSDO|Numerical optimization|66.82|2,497.760|1/1|100.0%|12.446|24.549|2,454.942|25.309|0|0|0|2.640|2.288|12.582|
|FanMSDF|Numerical optimization|75.95|2,634.438|1/1|100.0%|11.417|25.490|2,548.977|39.911|0|0|0|4.703|4.638|36.209|
|SigPark|Numerical optimization|80.48|2,702.357|1/1|100.0%|11.953|25.071|2,507.089|24.957|0|0|0|2.385|1.199|166.728|
|GHATarget|Sampling and search|90.71|2,855.536|1/1|100.0%|2.113|23.160|2,315.990|25.630|0|0|0|35.619|7.915|470.381|
|WadaPPR|Geometric|96.59|2,943.565|1/1|100.0%|0.742|28.606|2,860.588|44.752|0|0|0|9.012|0.377|28.836|
|JuniorCG|Sampling and search|106.79|3,096.307|1/1|100.0%|9.686|30.371|3,037.123|47.672|0|0|0|2.388|0.246|8.879|
|StateRoadmap|Sampling and search|110.32|3,149.163|1/1|100.0%|1.548|13.378|1,337.829|22.993|0|0|0|212.571|13.933|1,561.836|
|DirectMap|Sampling and search|130.66|3,453.680|1/1|100.0%|4.172|27.643|2,764.265|45.333|0|0|0|524.379|97.172|22.531|
|CaoNeighbor|Numerical optimization|137.74|3,559.622|1/1|100.0%|10.581|33.394|3,339.377|35.122|0|0|0|15.933|7.056|162.135|
|GuoStrategy|Sampling and search|140.29|3,597.932|1/1|100.0%|0.563|35.233|3,523.331|43.848|0|0|0|0.092|0.025|30.637|
|BicchiTangents|Sampling and search|146.03|3,683.804|1/1|100.0%|0.171|14.736|1,473.608|24.147|0|0|0|37.273|169.904|1,978.873|
|STC|Numerical optimization|161.05|3,908.728|1/1|100.0%|11.525|33.620|3,362.020|87.062|0|0|0|33.490|17.524|408.632|
|HA&#42;+CG|Sampling and search|166.69|3,993.178|1/1|100.0%|11.032|39.321|3,932.077|52.558|0|0|0|0.224|0.102|8.217|
|BiRRT_HC|Geometric|167.18|4,000.474|30/30|100.0%|0.051|39.157|3,915.745|64.227|0|0|0|1.012|0.631|18.860|
|BetaPark|Geometric|169.03|4,028.209|1/1|100.0%|12.791|39.713|3,971.299|51.535|0|0|0|1.194|0.634|3.547|
|TEB|Sampling and search|171.02|4,058.022|30/30|100.0%|17.682|39.847|3,984.660|51.093|0|0|0|5.028|0.433|16.809|
|LamirauxSmooth|Geometric|200.91|4,505.468|30/30|100.0%|25.533|44.367|4,436.731|60.745|0|0|0|2.050|0.956|4.986|
|LIOM|Numerical optimization|201.50|4,514.402|1/1|100.0%|27.010|38.865|3,886.540|99.478|0|0|0|78.251|11.295|438.837|
|CC_PRM|Geometric|220.95|4,805.623|30/30|100.0%|0.233|47.381|4,738.076|57.189|0|0|0|1.830|0.208|8.321|
|BackCC|Sampling and search|228.05|4,911.955|1/1|100.0%|9.837|48.438|4,843.825|62.016|0|0|0|2.259|2.232|1.623|
|GearQP|Sampling and search|244.87|5,163.818|1/1|100.0%|11.417|47.878|4,787.845|37.821|0|0|0|14.177|6.236|317.739|
|BiRRT_HCR|Geometric|278.56|5,668.222|30/30|100.0%|0.140|55.766|5,576.624|72.447|0|0|0|3.143|0.154|15.855|
|HJBA|Sampling and search|291.19|5,857.253|30/30|100.0%|21.412|19.994|1,999.426|31.854|0|26|0|101.329|276.207|3,448.436|
|RITP|Numerical optimization|305.64|6,073.645|1/1|100.0%|9.862|60.319|6,031.890|40.717|0|0|0|0.408|0.030|0.600|
|ArtRef|Numerical optimization|351.00|6,752.875|1/1|100.0%|12.824|66.516|6,651.625|42.913|0|0|0|9.249|1.201|47.887|
|HuaTunnel|Numerical optimization|468.42|8,511.001|1/1|100.0%|17.622|79.303|7,930.282|47.720|0|0|0|6.479|1.577|524.942|
|IMPlanner|Sampling and search|472.48|8,571.767|1/1|100.0%|0.197|26.112|2,611.159|45.911|0|0|0|10.058|4.875|5,899.765|
|PrAC|Sampling and search|579.82|10,179.003|1/1|100.0%|0.434|43.072|4,307.152|79.123|0|0|0|77.305|27.690|5,687.732|
|TDR_OBCA|Numerical optimization|628.39|10,906.156|1/1|100.0%|20.368|32.109|3,210.903|49.366|0|0|0|257.028|355.367|7,033.492|
|Sinusoid_RTR|Geometric|842.32|14,109.337|9/30|30.0%|4.029|137.581|13,758.089|267.344|0|0|0|2.182|1.307|80.415|
|RTR_TTS|Geometric|1,262.13|20,395.149|20/30|66.7%|6.735|201.328|20,132.776|219.719|0|0|0|1.337|0.415|40.901|
|RRTStarConnect|Sampling and search|1,523.25|24,304.913|30/30|100.0%|0.088|33.340|3,333.983|56.895|0|23|0|211.362|582.752|20,119.921|
|AntiY|Sampling and search|2,289.79|35,782.400|1/1|100.0%|0.123|23.188|2,318.758|38.379|0|0|0|3.904|7.594|33,413.765|
|WGRRT|Sampling and search|12,782.40|192,888.384|30/30|100.0%|0.823|45.228|4,522.838|77.794|0|27|0|2,602.977|3,777.013|181,907.763|
|OSEHS|Sampling and search|—|—|1/1|100.0%|4.544|—|—|—|0|1|0|—|—|—|
|TriangleArea|Numerical optimization|—|—|1/1|100.0%|11.200|—|—|—|0|1|0|—|—|—|
|ReducedSeed|Numerical optimization|—|—|1/1|100.0%|11.436|—|—|—|0|1|0|—|—|—|
|SuGlobal|Numerical optimization|—|—|1/1|100.0%|11.590|—|—|—|0|1|0|—|—|—|
|AnytimePSRO|Numerical optimization|—|—|1/1|100.0%|11.809|—|—|—|0|1|0|—|—|—|
|H_OBCA|Numerical optimization|—|—|1/1|100.0%|12.534|—|—|—|0|1|0|—|—|—|
|LaumondRS|Geometric|—|—|30/30|100.0%|15.921|—|—|—|0|30|0|—|—|—|
|PointGap|Numerical optimization|—|—|1/1|100.0%|17.451|—|—|—|0|1|0|—|—|—|
|BL_Dijkstra|Sampling and search|—|—|1/1|100.0%|19.561|—|—|—|0|1|0|—|—|—|
|BOMP|Numerical optimization|—|—|1/1|100.0%|27.699|—|—|—|0|1|0|—|—|—|
|IPDDP|Numerical optimization|—|—|0/1|0.0%|10.376|—|—|—|0|—|—|—|—|—|
|IndirectOCP|Numerical optimization|—|—|0/1|0.0%|17.939|—|—|—|0|—|—|—|—|—|
|SE2_NMPC|Numerical optimization|—|—|0/1|0.0%|48.883|—|—|—|0|—|—|—|—|—|

[Case data](cases/Case09.mat) · [Plot data](figures/data/HA_CG_09_01.npz) · [Cost key](#cost-of-a-contact-free-execution) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-10)

### Case 10

**Wall-side bay · parking at aisle end.** A side wall bounds the bay at the end of the aisle. The goal leaves about 0.51 m behind the vehicle at the back wall.

![Case 10. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-10.png)

**Case reference cost 1,153.621** · HyperplaneOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open contacts|Contact runs|Stalled|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|HyperplaneOCP|Numerical optimization|**0**|1,153.621|1/1|100.0%|21.636|11.300|1,130.008|19.910|0|0|0|0.311|0.051|3.342|
|SE2_NMPC|Numerical optimization|0.89|1,163.868|1/1|100.0%|22.969|11.225|1,122.545|23.208|0|0|0|2.095|1.509|14.511|
|IndirectOCP|Numerical optimization|3.29|1,191.544|1/1|100.0%|9.717|11.671|1,167.077|21.472|0|0|0|0.492|0.034|2.470|
|VPF|Numerical optimization|36.93|1,579.661|1/1|100.0%|7.968|15.081|1,508.070|27.010|0|0|0|1.721|3.915|38.945|
|AnytimePSRO|Numerical optimization|44.63|1,668.443|1/1|100.0%|8.515|15.249|1,524.898|17.200|0|0|0|9.572|3.863|112.910|
|ReducedSeed|Numerical optimization|49.30|1,722.342|1/1|100.0%|8.675|15.134|1,513.377|32.400|0|0|0|9.344|7.353|159.868|
|HullLocal|Numerical optimization|50.97|1,741.648|1/1|100.0%|37.050|17.304|1,730.408|9.062|0|0|0|0.460|0.017|1.702|
|PointGap|Numerical optimization|53.81|1,774.331|1/1|100.0%|8.320|17.527|1,752.694|17.323|0|0|0|1.276|0.058|2.981|
|CubicSDO|Numerical optimization|66.19|1,917.244|1/1|100.0%|8.771|18.770|1,876.997|22.529|0|0|0|0.649|2.130|14.939|
|SuGlobal|Numerical optimization|70.85|1,970.959|1/1|100.0%|8.285|18.682|1,868.248|18.915|0|0|0|6.011|2.041|75.745|
|SigPark|Numerical optimization|75.61|2,025.870|1/1|100.0%|8.617|18.754|1,875.408|21.818|0|0|0|5.523|1.837|121.285|
|GHATarget|Sampling and search|91.13|2,204.923|1/1|100.0%|1.858|19.504|1,950.428|11.806|0|0|0|132.128|2.161|108.400|
|BOMP|Numerical optimization|94.08|2,238.910|1/1|100.0%|15.393|20.972|2,097.242|14.143|0|0|0|0.194|0.007|127.323|
|FanMSDF|Numerical optimization|94.87|2,248.029|1/1|100.0%|9.097|22.244|2,224.359|17.258|0|0|0|1.288|0.122|5.003|
|JuniorCG|Sampling and search|101.64|2,326.141|1/1|100.0%|6.812|22.745|2,274.536|33.906|0|0|0|1.701|0.200|15.798|
|TriangleArea|Numerical optimization|107.03|2,388.300|1/1|100.0%|8.432|15.197|1,519.690|32.588|0|0|0|8.698|5.800|821.525|
|GearQP|Sampling and search|122.50|2,566.751|1/1|100.0%|9.173|24.072|2,407.182|24.202|0|0|0|6.147|0.297|128.923|
|GuoStrategy|Sampling and search|124.09|2,585.131|1/1|100.0%|0.436|25.473|2,547.280|34.159|0|0|0|1.864|2.54e-05|1.828|
|AntiY|Sampling and search|155.89|2,952.023|1/1|100.0%|0.018|25.056|2,505.562|38.901|0|0|0|76.019|12.790|318.751|
|CaoNeighbor|Numerical optimization|156.41|2,957.968|1/1|100.0%|7.614|28.376|2,837.567|20.491|0|0|0|5.349|2.824|91.737|
|WadaPPR|Geometric|166.77|3,077.532|1/1|100.0%|3.101|29.616|2,961.634|37.827|0|0|0|0.084|0.018|77.969|
|BackCC|Sampling and search|168.97|3,102.838|1/1|100.0%|6.872|30.646|3,064.562|33.819|0|0|0|2.533|0.051|1.873|
|IPDDP|Numerical optimization|195.92|3,413.798|1/1|100.0%|7.383|32.607|3,260.679|24.529|0|0|0|17.233|4.417|106.939|
|BetaPark|Geometric|199.65|3,456.801|1/1|100.0%|7.860|34.077|3,407.714|36.104|0|0|0|6.692|1.730|4.561|
|TEB|Sampling and search|199.81|3,458.660|30/30|100.0%|13.796|34.129|3,412.921|35.564|0|0|0|3.350|0.148|6.678|
|HA&#42;+CG|Sampling and search|239.94|3,921.570|1/1|100.0%|10.641|38.650|3,864.968|39.424|0|0|0|2.521|0.378|14.279|
|RITP|Numerical optimization|262.52|4,182.069|1/1|100.0%|6.886|41.578|4,157.840|23.298|0|0|0|0.218|0.065|0.648|
|LaumondRS|Geometric|277.89|4,359.445|30/30|100.0%|13.870|15.832|1,583.212|23.287|0|27|0|9.221|45.099|2,698.626|
|LamirauxSmooth|Geometric|331.50|4,977.926|30/30|100.0%|8.221|48.712|4,871.211|87.931|0|0|0|12.251|0.262|6.271|
|CC_PRM|Geometric|357.78|5,281.052|30/30|100.0%|0.446|52.082|5,208.222|61.291|0|0|0|2.145|0.189|9.205|
|BiRRT_HC|Geometric|390.86|5,662.717|30/30|100.0%|0.054|55.308|5,530.778|92.855|0|0|0|2.974|0.656|35.455|
|ArtRef|Numerical optimization|397.36|5,737.648|1/1|100.0%|9.587|56.705|5,670.483|24.537|0|0|0|0.739|8.939|32.950|
|WGRRT|Sampling and search|419.69|5,995.206|29/30|96.7%|3.750|37.675|3,767.547|63.456|0|23|0|143.204|343.534|1,677.465|
|RTR_TTS|Geometric|425.57|6,063.046|30/30|100.0%|0.038|60.272|6,027.205|25.158|0|0|0|5.175|3.87e-10|5.509|
|BiRRT_HCR|Geometric|522.70|7,183.631|30/30|100.0%|0.178|70.729|7,072.879|92.017|0|0|0|2.059|0.154|16.522|
|LIOM|Numerical optimization|582.84|7,877.420|1/1|100.0%|16.835|71.928|7,192.800|111.432|0|0|0|41.548|1.802|529.839|
|PrAC|Sampling and search|619.06|8,295.193|1/1|100.0%|0.594|35.844|3,584.414|59.793|0|0|0|9.224|0.001|4,641.762|
|StateRoadmap|Sampling and search|982.82|12,491.696|1/1|100.0%|1.211|35.273|3,527.350|71.960|0|0|0|373.675|756.530|7,762.181|
|Sinusoid_RTR|Geometric|1,011.28|12,819.927|8/30|26.7%|6.006|125.504|12,550.391|204.416|0|0|0|3.413|0.457|61.250|
|IMPlanner|Sampling and search|1,430.19|17,652.593|1/1|100.0%|4.518|38.863|3,886.286|70.036|0|0|0|661.557|141.810|12,892.903|
|RRTStarConnect|Sampling and search|2,786.65|33,301.059|30/30|100.0%|0.121|39.874|3,987.426|65.216|0|11|0|81.192|204.501|28,962.724|
|BicchiTangents|Sampling and search|—|—|1/1|100.0%|0.164|—|—|—|0|1|0|—|—|—|
|BL_Dijkstra|Sampling and search|—|—|1/1|100.0%|6.055|—|—|—|0|1|0|—|—|—|
|H_OBCA|Numerical optimization|—|—|1/1|100.0%|9.445|—|—|—|0|1|0|—|—|—|
|TDR_OBCA|Numerical optimization|—|—|1/1|100.0%|12.968|—|—|—|0|1|0|—|—|—|
|HJBA|Sampling and search|—|—|30/30|100.0%|21.987|—|—|—|0|30|0|—|—|—|
|DirectMap|Sampling and search|—|—|0/1|0.0%|1.451|—|—|—|0|—|—|—|—|—|
|STC|Numerical optimization|—|—|0/1|0.0%|9.102|—|—|—|0|—|—|—|—|—|
|HuaTunnel|Numerical optimization|—|—|0/1|0.0%|14.877|—|—|—|0|—|—|—|—|—|
|OSEHS|Sampling and search|—|—|0/1|0.0%|97.029|—|—|—|0|—|—|—|—|—|

[Case data](cases/Case10.mat) · [Plot data](figures/data/HA_CG_10_01.npz) · [Cost key](#cost-of-a-contact-free-execution) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-11)

### Case 11

**Tandem carport · rear position parking.** The target lies behind an occupied tandem space. Four roof-support columns constrain the approach along the sides of the carport.

![Case 11. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-11.png)

**Case reference cost 912.149** · IndirectOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open contacts|Contact runs|Stalled|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|IndirectOCP|Numerical optimization|**0**|912.149|1/1|100.0%|2.070|8.872|887.184|22.470|0|0|0|1.522|0.066|0.907|
|HyperplaneOCP|Numerical optimization|0.07|912.802|1/1|100.0%|13.928|8.734|873.359|21.241|0|0|0|1.395|2.983|13.823|
|SE2_NMPC|Numerical optimization|2.62|936.033|1/1|100.0%|13.294|8.675|867.473|22.336|0|0|0|12.182|7.603|26.439|
|H_OBCA|Numerical optimization|27.17|1,160.004|1/1|100.0%|4.273|11.387|1,138.653|16.219|0|0|0|2.076|0.303|2.752|
|PointGap|Numerical optimization|29.75|1,183.487|1/1|100.0%|2.189|11.650|1,165.008|16.039|0|0|0|1.443|0.015|0.981|
|AnytimePSRO|Numerical optimization|29.82|1,184.135|1/1|100.0%|2.490|10.621|1,062.111|19.552|0|0|0|28.748|19.061|54.662|
|TriangleArea|Numerical optimization|30.55|1,190.851|1/1|100.0%|2.308|10.503|1,050.253|23.333|0|0|0|32.313|29.602|55.350|
|ReducedSeed|Numerical optimization|31.27|1,197.418|1/1|100.0%|2.538|10.537|1,053.696|23.384|0|0|0|33.359|31.010|55.970|
|BOMP|Numerical optimization|42.78|1,302.410|1/1|100.0%|7.963|12.557|1,255.723|17.271|0|0|0|1.086|0.194|28.135|
|FanMSDF|Numerical optimization|48.11|1,350.953|1/1|100.0%|4.159|13.201|1,320.113|20.042|0|0|0|2.406|0.187|8.205|
|HullLocal|Numerical optimization|54.68|1,410.881|1/1|100.0%|11.589|13.935|1,393.511|15.080|0|0|0|1.552|0.034|0.705|
|CubicSDO|Numerical optimization|60.96|1,468.185|1/1|100.0%|2.739|14.403|1,440.290|16.527|0|0|0|0.771|2.974|7.623|
|SigPark|Numerical optimization|78.54|1,628.517|1/1|100.0%|2.235|15.221|1,522.053|16.394|0|0|0|23.681|10.316|56.074|
|HuaTunnel|Numerical optimization|83.00|1,669.215|1/1|100.0%|5.049|15.837|1,583.670|16.343|0|0|0|23.189|2.083|43.929|
|JuniorCG|Sampling and search|92.73|1,757.982|1/1|100.0%|0.315|17.325|1,732.517|23.029|0|0|0|0.671|0.135|1.631|
|BackCC|Sampling and search|101.82|1,840.853|1/1|100.0%|0.322|18.183|1,818.264|20.905|0|0|0|0.550|0.144|0.990|
|SuGlobal|Numerical optimization|107.67|1,894.228|1/1|100.0%|2.068|17.613|1,761.264|28.851|0|0|0|23.081|4.836|76.195|
|CaoNeighbor|Numerical optimization|115.24|1,963.307|1/1|100.0%|1.958|18.742|1,874.223|15.227|0|0|0|19.010|5.965|48.882|
|BicchiTangents|Sampling and search|117.01|1,979.431|1/1|100.0%|0.189|13.614|1,361.354|24.155|0|0|0|73.448|11.148|509.326|
|GearQP|Sampling and search|122.95|2,033.658|1/1|100.0%|1.672|19.180|1,917.953|26.872|0|0|0|23.683|4.499|60.651|
|HA&#42;+CG|Sampling and search|143.83|2,224.128|1/1|100.0%|0.951|21.928|2,192.819|24.092|0|0|0|0.915|0.083|6.218|
|TEB|Sampling and search|145.33|2,237.735|30/30|100.0%|7.136|22.092|2,209.173|23.719|0|0|0|2.454|0.100|2.290|
|RTR_TTS|Geometric|145.77|2,241.815|30/30|100.0%|0.064|22.005|2,200.503|25.764|0|0|0|4.672|4.38e-08|10.876|
|StateRoadmap|Sampling and search|151.35|2,292.704|1/1|100.0%|2.460|16.017|1,601.724|27.389|0|0|0|44.598|0.605|618.388|
|IPDDP|Numerical optimization|153.89|2,315.894|1/1|100.0%|0.753|21.861|2,186.123|14.762|0|0|0|33.796|8.636|72.578|
|BetaPark|Geometric|157.18|2,345.850|1/1|100.0%|0.350|23.127|2,312.714|24.190|0|0|0|5.826|1.397|1.723|
|GuoStrategy|Sampling and search|161.37|2,384.073|1/1|100.0%|0.265|23.493|2,349.303|32.783|0|0|0|0.407|0.003|1.577|
|WadaPPR|Geometric|176.77|2,524.546|1/1|100.0%|0.502|24.388|2,438.792|31.456|0|0|0|9.086|1.02e-04|45.212|
|Sinusoid_RTR|Geometric|180.02|2,554.169|30/30|100.0%|0.330|24.892|2,489.172|35.401|0|0|0|1.309|0.704|27.583|
|TDR_OBCA|Numerical optimization|184.87|2,598.461|1/1|100.0%|3.122|23.303|2,330.278|20.816|0|0|0|27.844|15.728|203.795|
|DirectMap|Sampling and search|230.94|3,018.636|1/1|100.0%|2.576|20.586|2,058.599|35.699|0|0|0|355.688|152.693|415.958|
|AntiY|Sampling and search|238.34|3,086.205|1/1|100.0%|0.837|19.877|1,987.729|33.958|0|0|0|0.714|1.673|1,062.131|
|OSEHS|Sampling and search|271.50|3,388.603|1/1|100.0%|0.243|19.377|1,937.740|30.603|0|0|0|170.432|446.358|803.470|
|RITP|Numerical optimization|292.06|3,576.186|1/1|100.0%|0.344|35.535|3,553.475|19.270|0|0|0|1.128|2.070|0.243|
|IMPlanner|Sampling and search|305.28|3,696.766|1/1|100.0%|0.198|19.697|1,969.659|30.021|0|0|0|41.695|2.817|1,652.573|
|ArtRef|Numerical optimization|315.66|3,791.426|1/1|100.0%|3.195|37.296|3,729.608|19.733|0|0|0|24.340|5.650|12.095|
|LaumondRS|Geometric|337.91|3,994.359|30/30|100.0%|0.792|15.247|1,524.749|22.893|0|28|0|23.863|99.096|2,323.757|
|BiRRT_HC|Geometric|386.72|4,439.611|30/30|100.0%|0.051|43.443|4,344.300|75.920|0|0|0|1.323|1.010|17.058|
|GHATarget|Sampling and search|387.10|4,443.043|1/1|100.0%|2.466|39.440|3,944.007|14.658|0|0|0|33.706|33.952|416.721|
|CC_PRM|Geometric|395.68|4,521.309|30/30|100.0%|0.150|44.528|4,452.775|58.455|0|0|0|2.047|0.326|7.706|
|WGRRT|Sampling and search|414.12|4,689.543|28/30|93.3%|6.106|41.629|4,162.857|68.142|0|26|0|195.276|188.633|74.635|
|BiRRT_HCR|Geometric|550.93|5,937.457|30/30|100.0%|0.108|58.462|5,846.176|76.422|0|0|0|3.015|0.282|11.563|
|LIOM|Numerical optimization|551.84|5,945.710|1/1|100.0%|21.096|50.675|5,067.505|141.176|0|0|0|31.563|1.519|703.946|
|PrAC|Sampling and search|563.36|6,050.787|1/1|100.0%|0.098|30.425|3,042.495|50.381|0|0|0|99.131|3.336|2,855.444|
|LamirauxSmooth|Geometric|910.91|9,221.024|30/30|100.0%|0.632|90.199|9,019.942|178.876|0|0|0|0.115|0.163|21.929|
|HJBA|Sampling and search|1,338.71|13,123.155|30/30|100.0%|27.103|27.890|2,789.003|44.446|0|26|0|841.920|56.593|9,391.193|
|RRTStarConnect|Sampling and search|3,390.89|31,842.086|30/30|100.0%|0.095|30.610|3,061.037|50.126|0|20|0|366.866|487.922|27,876.134|
|BL_Dijkstra|Sampling and search|—|—|1/1|100.0%|17.315|—|—|—|0|1|0|—|—|—|
|STC|Numerical optimization|—|—|0/1|0.0%|3.685|—|—|—|0|—|—|—|—|—|
|VPF|Numerical optimization|—|—|0/1|0.0%|4.977|—|—|—|0|—|—|—|—|—|

[Case data](cases/Case11.mat) · [Plot data](figures/data/HA_CG_11_01.npz) · [Cost key](#cost-of-a-contact-free-execution) · [Overall results](#overall-results) · [All scenes](#parking-scenes) · [Next case](#case-12)

### Case 12

**Offset doorway · wall-side garage parking.** A 3.6 m opening leads into a garage. Its centerline lies 3.0 m from the wall-side target centerline, requiring lateral repositioning inside.

![Case 12. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-12.png)

**Case reference cost 1,150.225** · HyperplaneOCP, trial 1.

|Planner|Family|Loss %|Mean cost|Solved|Success|Plan s|Execution s|100T|Smooth|Open contacts|Contact runs|Stalled|Final XY|Final yaw|Track|
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|HyperplaneOCP|Numerical optimization|**0**|1,150.225|1/1|100.0%|11.024|11.202|1,120.180|21.947|0|0|0|1.303|3.005|3.789|
|SE2_NMPC|Numerical optimization|1.97|1,172.937|1/1|100.0%|15.211|11.146|1,114.636|23.170|0|0|0|3.633|5.598|25.900|
|IndirectOCP|Numerical optimization|2.52|1,179.225|1/1|100.0%|7.001|11.540|1,154.036|22.130|0|0|0|0.376|0.106|2.577|
|H_OBCA|Numerical optimization|14.22|1,313.817|1/1|100.0%|10.195|12.938|1,293.850|16.463|0|0|0|1.067|0.364|2.073|
|VPF|Numerical optimization|20.02|1,380.450|1/1|100.0%|7.517|12.518|1,251.781|20.275|0|0|0|12.460|13.118|82.816|
|AnytimePSRO|Numerical optimization|24.84|1,435.976|1/1|100.0%|7.456|12.143|1,214.338|21.094|0|0|0|5.045|37.861|157.638|
|ReducedSeed|Numerical optimization|25.69|1,445.675|1/1|100.0%|8.546|12.011|1,201.068|28.468|0|0|0|22.128|44.834|149.177|
|PointGap|Numerical optimization|26.05|1,449.833|1/1|100.0%|6.880|14.345|1,434.508|12.976|0|0|0|0.428|0.121|1.800|
|TriangleArea|Numerical optimization|31.31|1,510.356|1/1|100.0%|7.979|11.977|1,197.733|28.360|0|0|0|21.799|45.071|217.393|
|CubicSDO|Numerical optimization|40.41|1,615.074|1/1|100.0%|14.557|15.732|1,573.238|20.322|0|0|0|1.202|1.472|18.840|
|FanMSDF|Numerical optimization|50.71|1,733.558|1/1|100.0%|6.475|16.868|1,686.795|24.676|0|0|0|2.387|0.293|19.407|
|HullLocal|Numerical optimization|52.09|1,749.328|1/1|100.0%|11.832|17.358|1,735.813|11.077|0|0|0|0.520|0.144|1.776|
|SuGlobal|Numerical optimization|60.64|1,847.736|1/1|100.0%|7.262|16.681|1,668.050|21.088|0|0|0|16.961|3.466|138.171|
|BOMP|Numerical optimization|62.59|1,870.118|1/1|100.0%|15.059|17.995|1,799.479|13.149|0|0|0|0.252|0.019|57.219|
|SigPark|Numerical optimization|62.84|1,873.074|1/1|100.0%|8.308|16.523|1,652.336|19.066|0|0|0|15.354|22.897|163.421|
|LIOM|Numerical optimization|75.25|2,015.800|1/1|100.0%|20.665|18.220|1,821.968|26.191|0|0|0|33.007|9.884|124.749|
|CaoNeighbor|Numerical optimization|100.09|2,301.470|1/1|100.0%|6.279|20.922|2,092.218|17.789|0|0|0|16.087|13.638|161.737|
|TDR_OBCA|Numerical optimization|111.99|2,438.397|1/1|100.0%|18.733|20.450|2,045.021|29.609|0|0|0|27.299|69.849|266.620|
|GuoStrategy|Sampling and search|114.08|2,462.370|1/1|100.0%|0.170|24.270|2,426.966|31.739|0|0|0|0.243|0.003|3.419|
|WadaPPR|Geometric|116.89|2,494.748|1/1|100.0%|0.183|24.149|2,414.893|25.700|0|0|0|4.486|1.531|48.138|
|IPDDP|Numerical optimization|130.43|2,650.423|1/1|100.0%|5.750|24.408|2,440.784|16.465|0|0|0|26.177|4.173|162.824|
|GHATarget|Sampling and search|130.91|2,656.022|1/1|100.0%|2.730|24.636|2,463.570|17.688|0|0|0|15.307|9.393|150.064|
|AntiY|Sampling and search|146.58|2,836.190|1/1|100.0%|0.121|20.308|2,030.776|35.991|0|0|0|0.989|0.489|767.946|
|BetaPark|Geometric|159.32|2,982.772|1/1|100.0%|6.044|29.355|2,935.509|30.678|0|0|0|9.135|3.893|3.556|
|BiRRT_HC|Geometric|174.80|3,160.802|30/30|100.0%|0.051|30.895|3,089.467|50.170|0|0|0|1.095|0.460|19.610|
|TEB|Sampling and search|183.69|3,263.075|30/30|100.0%|13.323|32.148|3,214.820|31.383|0|0|0|5.627|0.680|10.566|
|HA&#42;+CG|Sampling and search|188.78|3,321.586|1/1|100.0%|7.663|32.752|3,275.239|32.697|0|0|0|4.869|0.932|7.849|
|DirectMap|Sampling and search|201.23|3,464.866|1/1|100.0%|2.194|13.564|1,356.397|22.821|0|0|0|438.561|517.142|1,129.946|
|BackCC|Sampling and search|203.56|3,491.656|1/1|100.0%|5.254|34.378|3,437.804|49.999|0|0|0|1.116|0.051|2.687|
|BiRRT_HCR|Geometric|284.99|4,428.235|30/30|100.0%|0.132|43.571|4,357.123|56.372|0|0|0|2.970|0.077|11.693|
|ArtRef|Numerical optimization|289.77|4,483.254|1/1|100.0%|10.327|42.838|4,283.830|22.782|0|0|0|112.305|32.562|31.775|
|GearQP|Sampling and search|316.14|4,786.599|1/1|100.0%|9.522|43.447|4,344.661|20.753|0|0|0|52.722|70.268|298.196|
|CC_PRM|Geometric|331.01|4,957.620|30/30|100.0%|1.044|48.872|4,887.169|61.211|0|0|0|2.006|0.257|6.977|
|RITP|Numerical optimization|357.14|5,258.174|1/1|100.0%|5.304|52.288|5,228.842|24.799|0|0|0|1.020|3.292|0.220|
|StateRoadmap|Sampling and search|651.91|8,648.684|1/1|100.0%|1.968|14.710|1,470.979|22.986|0|0|0|701.371|566.576|5,886.771|
|LamirauxSmooth|Geometric|1,072.15|13,482.337|30/30|100.0%|6.873|131.867|13,186.706|263.136|0|0|0|2.763|2.300|27.432|
|PrAC|Sampling and search|1,352.91|16,711.749|1/1|100.0%|0.075|22.703|2,270.311|38.290|0|0|0|959.285|916.911|12,526.952|
|RRTStarConnect|Sampling and search|1,553.05|19,013.817|30/30|100.0%|0.226|22.271|2,227.084|36.680|0|15|0|551.274|894.153|15,304.626|
|Sinusoid_RTR|Geometric|1,750.79|21,288.240|3/30|10.0%|5.488|206.765|20,676.465|476.150|0|0|0|1.427|1.336|132.862|
|IMPlanner|Sampling and search|2,020.70|24,392.765|1/1|100.0%|0.421|24.627|2,462.742|43.926|0|0|0|964.308|2,349.067|18,572.721|
|HJBA|Sampling and search|3,908.90|46,111.365|30/30|100.0%|23.157|15.628|1,562.756|22.975|0|19|0|896.260|1,461.150|42,168.224|
|RTR_TTS|Geometric|6,152.51|71,917.949|19/30|63.3%|8.605|711.283|71,128.283|742.017|0|0|0|1.438|0.226|45.985|
|BicchiTangents|Sampling and search|—|—|1/1|100.0%|0.181|—|—|—|0|1|0|—|—|—|
|WGRRT|Sampling and search|—|—|30/30|100.0%|4.205|—|—|—|0|30|0|—|—|—|
|LaumondRS|Geometric|—|—|30/30|100.0%|12.380|—|—|—|0|30|0|—|—|—|
|OSEHS|Sampling and search|—|—|1/1|100.0%|14.768|—|—|—|0|1|0|—|—|—|
|BL_Dijkstra|Sampling and search|—|—|1/1|100.0%|26.145|—|—|—|0|1|0|—|—|—|
|JuniorCG|Sampling and search|—|—|0/1|0.0%|5.181|—|—|—|0|—|—|—|—|—|
|STC|Numerical optimization|—|—|0/1|0.0%|7.831|—|—|—|0|—|—|—|—|—|
|HuaTunnel|Numerical optimization|—|—|0/1|0.0%|14.518|—|—|—|0|—|—|—|—|—|

[Case data](cases/Case12.mat) · [Plot data](figures/data/HA_CG_12_01.npz) · [Cost key](#cost-of-a-contact-free-execution) · [Overall results](#overall-results) · [All scenes](#parking-scenes)

## Overall results

**4,180 of 4,428 calls passed the open-loop checks.** Among those accepted plans, **3,401** ran without contact. Every admitted execution ran through its final stop. [Starting states](results/initial_states.json) · [Submitted poses](results/input_checks.json) · [Gear changes and stops](results/direction_audit.json)

Read **[Loss %](scoring/README.md#ranking-and-coverage)** alongside **Success**, **Cases** and **Clear**. Each case contributes the mean over its contact-free executions. These case means receive equal weight. Each loss uses the reference for that case. A low loss based on a few tasks can rank ahead of a result covering all twelve.

| Column | Meaning |
|---|---|
| Solved · Success | Accepted plans over all calls and the corresponding percentage. The 39 deterministic planners have 12 calls each. The 11 randomized planners have 360 each. |
| Cases | Number of tasks with at least one scored execution, out of 12. |
| Clear · Stalled | Contact-free executions over accepted plans, and the number stopped early by the watchdog. A stalled execution can be contact-free. |
| Plan s · Execution s | Mean planning wall time over every call, and mean simulated time to rest over cases with a score, both in seconds. |
| Mean cost · Loss % | Mean execution cost J and mean percentage loss relative to each case reference. Lower is better for both. The table is sorted by loss. |

**Survey** · ○ marks the 38 implementations whose sources include a study in the survey's 167. × marks the 12 with sources only in the wider collection of 805. Planner names link to the code.


|Planner|Family|Survey|Loss %|Mean cost|Solved|Success|Cases|Clear|Stalled|Plan s|Execution s|
|---|---|:---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
|[IndirectOCP](planners/IndirectOCP)|Numerical optimization|○|**1.03**|1,071.771|9/12|75.0%|9/12|9/9|0|5.341|10.470|
|[HyperplaneOCP](planners/HyperplaneOCP)|Numerical optimization|×|2.09|1,143.842|12/12|100.0%|12/12|12/12|0|11.656|10.774|
|[SE2_NMPC](planners/SE2_NMPC)|Numerical optimization|○|3.45|1,121.378|11/12|91.7%|11/12|11/11|0|13.853|10.374|
|[H_OBCA](planners/H_OBCA)|Numerical optimization|○|17.81|1,177.448|12/12|100.0%|7/12|7/12|0|5.826|11.600|
|[AnytimePSRO](planners/AnytimePSRO)|Numerical optimization|×|24.52|1,359.046|12/12|100.0%|11/12|11/12|0|4.666|11.753|
|[ReducedSeed](planners/ReducedSeed)|Numerical optimization|×|27.64|1,390.995|12/12|100.0%|11/12|11/12|0|4.939|11.677|
|[PointGap](planners/PointGap)|Numerical optimization|○|29.94|1,412.027|12/12|100.0%|11/12|11/12|0|4.883|13.940|
|[TriangleArea](planners/TriangleArea)|Numerical optimization|○|32.65|1,451.429|12/12|100.0%|11/12|11/12|0|5.167|11.638|
|[VPF](planners/VPF)|Numerical optimization|○|46.04|1,658.117|11/12|91.7%|11/12|11/11|0|5.547|15.825|
|[CubicSDO](planners/CubicSDO)|Numerical optimization|○|46.11|1,647.011|12/12|100.0%|12/12|12/12|0|5.912|15.983|
|[HullLocal](planners/HullLocal)|Numerical optimization|○|49.80|1,662.056|12/12|100.0%|12/12|12/12|0|12.178|16.468|
|[FanMSDF](planners/FanMSDF)|Numerical optimization|○|50.28|1,686.884|12/12|100.0%|12/12|12/12|0|4.608|16.385|
|[SuGlobal](planners/SuGlobal)|Numerical optimization|○|52.69|1,656.626|12/12|100.0%|11/12|11/12|0|4.436|15.293|
|[BOMP](planners/BOMP)|Numerical optimization|○|55.32|1,645.115|12/12|100.0%|8/12|8/12|0|12.207|15.877|
|[SigPark](planners/SigPark)|Numerical optimization|×|59.23|1,797.438|12/12|100.0%|12/12|12/12|0|5.285|16.475|
|[STC](planners/STC)|Numerical optimization|×|73.45|2,036.411|7/12|58.3%|7/12|7/7|0|6.369|17.250|
|[JuniorCG](planners/JuniorCG)|Sampling and search|×|79.37|2,009.948|11/12|91.7%|11/12|11/11|0|2.635|19.732|
|[GuoStrategy](planners/GuoStrategy)|Sampling and search|○|97.53|2,194.936|11/12|91.7%|11/12|11/11|0|0.835|21.605|
|[CaoNeighbor](planners/CaoNeighbor)|Numerical optimization|○|103.65|2,293.152|12/12|100.0%|12/12|12/12|0|3.657|21.559|
|[WadaPPR](planners/WadaPPR)|Geometric|○|107.23|2,265.493|11/12|91.7%|11/12|11/11|0|0.479|22.042|
|[GHATarget](planners/GHATarget)|Sampling and search|×|109.64|2,287.252|12/12|100.0%|12/12|12/12|0|2.171|20.648|
|[BetaPark](planners/BetaPark)|Geometric|○|128.82|2,572.944|12/12|100.0%|12/12|12/12|0|3.868|25.325|
|[TEB](planners/TEB)|Sampling and search|○|130.59|2,593.289|360/360|100.0%|12/12|360/360|0|9.269|25.532|
|[IPDDP](planners/IPDDP)|Numerical optimization|○|131.45|2,511.485|11/12|91.7%|11/12|11/11|0|3.412|23.678|
|[HA&#42;+CG](planners/HA_CG)|Sampling and search|○|136.55|2,659.742|12/12|100.0%|12/12|12/12|0|4.670|26.112|
|[BackCC](planners/BackCC)|Sampling and search|○|150.05|2,856.408|12/12|100.0%|12/12|12/12|0|2.665|28.162|
|[TDR_OBCA](planners/TDR_OBCA)|Numerical optimization|○|166.40|3,174.340|12/12|100.0%|9/12|9/12|0|9.177|20.204|
|[GearQP](planners/GearQP)|Sampling and search|○|171.67|3,139.482|12/12|100.0%|12/12|12/12|0|5.398|29.176|
|[HuaTunnel](planners/HuaTunnel)|Numerical optimization|×|188.98|3,309.844|10/12|83.3%|10/12|10/10|0|9.817|30.805|
|[BiRRT_HC](planners/BiRRT_HC)|Geometric|○|213.86|3,506.113|360/360|100.0%|12/12|359/360|0|0.517|34.305|
|[DirectMap](planners/DirectMap)|Sampling and search|○|250.30|3,805.969|10/12|83.3%|10/12|10/10|0|2.616|17.664|
|[RITP](planners/RITP)|Numerical optimization|○|253.41|4,001.934|12/12|100.0%|12/12|12/12|0|2.703|39.782|
|[LIOM](planners/LIOM)|Numerical optimization|○|266.29|3,896.312|12/12|100.0%|12/12|12/12|0|11.853|34.632|
|[CC_PRM](planners/CC_PRM)|Geometric|○|295.58|4,451.761|360/360|100.0%|12/12|360/360|0|1.464|43.839|
|[ArtRef](planners/ArtRef)|Numerical optimization|○|300.13|4,490.070|12/12|100.0%|12/12|12/12|0|5.808|43.260|
|[BicchiTangents](planners/BicchiTangents)|Sampling and search|×|302.98|4,308.947|10/12|83.3%|8/12|8/10|0|0.183|14.221|
|[BiRRT_HCR](planners/BiRRT_HCR)|Geometric|×|336.86|4,838.555|340/360|94.4%|12/12|340/340|0|6.958|47.608|
|[StateRoadmap](planners/StateRoadmap)|Sampling and search|○|419.95|5,861.109|11/12|91.7%|11/12|11/11|0|2.013|16.785|
|[OSEHS](planners/OSEHS)|Sampling and search|○|679.32|9,169.997|9/12|75.0%|4/12|4/9|0|30.107|17.875|
|[LamirauxSmooth](planners/LamirauxSmooth)|Geometric|○|680.82|8,643.499|360/360|100.0%|12/12|360/360|0|4.649|84.578|
|[PrAC](planners/PrAC)|Sampling and search|○|704.63|8,985.448|11/12|91.7%|11/12|11/11|0|0.166|23.948|
|[Sinusoid_RTR](planners/Sinusoid_RTR)|Geometric|○|824.94|10,588.853|199/360|55.3%|12/12|199/199|0|3.045|102.941|
|[IMPlanner](planners/IMPlanner)|Sampling and search|○|844.10|10,699.493|12/12|100.0%|12/12|12/12|0|0.501|22.022|
|[BL_Dijkstra](planners/BL_Dijkstra)|Sampling and search|○|968.84|10,906.477|11/12|91.7%|3/12|3/11|0|18.024|16.092|
|[RTR_TTS](planners/RTR_TTS)|Geometric|×|1,167.06|14,738.692|326/360|90.6%|12/12|326/326|0|1.917|145.679|
|[AntiY](planners/AntiY)|Sampling and search|×|1,170.35|13,697.638|11/12|91.7%|11/12|11/11|0|0.127|19.301|
|[HJBA](planners/HJBA)|Sampling and search|○|1,499.15|18,277.708|360/360|100.0%|11/12|162/360|0|26.026|20.526|
|[RRTStarConnect](planners/RRTStarConnect)|Sampling and search|○|1,692.96|20,527.809|360/360|100.0%|12/12|228/360|0|0.353|25.022|
|[LaumondRS](planners/LaumondRS)|Geometric|○|3,630.19|41,928.186|360/360|100.0%|10/12|189/360|0|4.421|16.564|
|[WGRRT](planners/WGRRT)|Sampling and search|○|5,645.57|70,724.987|354/360|98.3%|11/12|109/354|0|2.469|41.984|

[Back to scenes](#parking-scenes) · [Case tables](#results-by-case) · [Evaluator](#evaluator)

## Methods and publications

The [paper-to-code index](protocol/literature_map.csv) links each implementation to its source pages, equations or procedural steps, code files and adaptation scope.

**Scope of the implementations.** The comparison includes established reference methods and selected implementations with reproducible inputs and inspectable solver outcomes. Each method uses one parameter set across all twelve tasks. These tasks informed tuning and selection. The tables include every registered call, including open-loop rejections and simulated contacts. Planning success counts accepted open-loop solutions. It does not imply a contact-free execution or exact terminal pose. Interpret quality together with coverage. The [adaptations](#implementation-adaptations) identify which part of each published method runs here.

Each row identifies the motion-generation mechanism and links to the source by DOI. The family follows the main contribution of the paper. A method can use a numerical refinement step while belonging to another family. For example, HA&#42;+CG uses search to find a route and optimization to refine it. The [mesh list](scoring/mesh_methods.json) separately identifies all 28 implementations evaluated at 400 optimization configurations.

[Geometric](#geometric) · [Sampling and search](#sampling-and-search) · [Numerical optimization](#numerical-optimization)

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
|[BicchiTangents](planners/BicchiTangents)|×|A graph of obstacle-supported circular arcs and common tangents yields a bounded-curvature path.|[Antonio Bicchi, Giuseppe Casalino, and Corrado Santilli, “Planning shortest bounded-curvature paths for a class of nonholonomic vehicles among obstacles,” IEEE International Conference on Robotics and Automation, 1995.](https://doi.org/10.1109/ROBOT.1995.525466)|
|[BL_Dijkstra](planners/BL_Dijkstra)|○|A direction-indexed search propagates six controls, minimizing reversals and breaking ties by path length.|[Jérôme Barraquand and Jean-Claude Latombe, “Nonholonomic multibody mobile robots: Controllability and motion planning in the presence of obstacles,” Algorithmica, 1993.](https://doi.org/10.1007/BF01891837)|
|[DirectMap](planners/DirectMap)|○|Forward and backward control maps supply candidate connections for local control refinement.|[Wei Liu et al., “Parking Like a Human: A Direct Trajectory Planning Solution,” IEEE Transactions on Intelligent Transportation Systems, 2017.](https://doi.org/10.1109/TITS.2017.2687047)|
|[GearQP](planners/GearQP)|○|A spatial quadratic program assigns squared speeds before gear-constrained trajectory optimization.|[Yiming Li et al., “Parking Trajectory Planning for Autonomous Mining Trucks: A Global Optimal Method Based on Divide-and-Conquer Strategy,” IEEE Transactions on Vehicular Technology, 2026.](https://doi.org/10.1109/TVT.2025.3604481)|
|[GHATarget](planners/GHATarget)|×|A search from the target provides candidate direction sequences for conditional trajectory optimization.|[Bai Li et al., “Mixed-Integer and Conditional Trajectory Planning for an Autonomous Mining Truck in Loading/Dumping Scenarios: A Global Optimization Approach,” IEEE Transactions on Intelligent Vehicles, 2023.](https://doi.org/10.1109/TIV.2022.3214777)|
|[GuoStrategy](planners/GuoStrategy)|○|The planner tests direct entry, adjustment, repeated reversals and detours in order.|[Dong Guo et al., “An automatic parking decision framework based on interactive perception prediction and multiple strategy planning,” Robotics and Autonomous Systems, 2026.](https://doi.org/10.1016/j.robot.2026.105520)|
|[HA&#42;+CG](planners/HA_CG)|○|A hybrid A\* search connects continuous vehicle poses, then conjugate-gradient optimization smooths the path.|[Dmitri Dolgov et al., “Path planning for autonomous vehicles in unknown semi-structured environments,” International Journal of Robotics Research, 2010.](https://doi.org/10.1177/0278364909359210)|
|[HJBA](planners/HJBA)|○|Hamilton–Jacobi reachability identifies safe intermediate states for bidirectional A\* search.|[Xuemin Chi et al., “Fast path planning for autonomous vehicle parking with safety-guarantee using Hamilton-Jacobi reachability,” IEEE Transactions on Vehicular Technology, 2026.](https://doi.org/10.1109/TVT.2026.3677282)|
|[IMPlanner](planners/IMPlanner)|○|A tiled distance field supports bidirectional search with variable step sizes.|[Weihuang Chen et al., “IM Planner: Efficient Path Planner Based on Incremental Patch Map in Unknown Environment,” IEEE Transactions on Instrumentation and Measurement, 2025.](https://doi.org/10.1109/TIM.2025.3547534)|
|[JuniorCG](planners/JuniorCG)|×|The free-space planner refines steering controls by conjugate gradients.|[Michael Montemerlo et al., “Junior: The Stanford entry in the urban challenge,” Journal of Field Robotics, 2008.](https://doi.org/10.1002/rob.20258)|
|[OSEHS](planners/OSEHS)|○|An orientation-aware chain of free-space circles guides a heuristic search over forward and reverse motions.|[Chao Chen, Markus Rickert, and Alois Knoll, “Path planning with orientation-aware space exploration guided heuristic search for autonomous parking and maneuvering,” IEEE Intelligent Vehicles Symposium, 2015.](https://doi.org/10.1109/IVS.2015.7225838)|
|[PrAC](planners/PrAC)|○|A motion-primitive lattice supports bidirectional search and graph smoothing.|[Alexander Botros and Stephen L. Smith, “Spatio-Temporal Lattice Planning Using Optimal Motion Primitives,” IEEE Transactions on Intelligent Transportation Systems, 2023.](https://doi.org/10.1109/TITS.2023.3297068)|
|[RRTStarConnect](planners/RRTStarConnect)|○|Two sampling trees use RRT\* rewiring and Reeds–Shepp connections to improve the path between the start and goal.|[Sebastian Klemm et al., “RRT\*-Connect: Faster, asymptotically optimal motion planning,” IEEE International Conference on Robotics and Biomimetics, 2015.](https://doi.org/10.1109/ROBIO.2015.7419012)|
|[StateRoadmap](planners/StateRoadmap)|○|A multiresolution roadmap connects guide intervals with paired arcs or clothoids.|[Yuichi Tazaki et al., “Parking Trajectory Planning Using Multiresolution State Roadmaps,” IEEE Transactions on Intelligent Vehicles, 2017.](https://doi.org/10.1109/TIV.2017.2769882)|
|[TEB](planners/TEB)|○|The planner explores distinct route topologies and optimizes vehicle states and time intervals along each elastic band.|[Christoph Rösmann, Frank Hoffmann, and Torsten Bertram, “Integrated online trajectory planning and optimization in distinctive topologies,” Robotics and Autonomous Systems, 2017.](https://doi.org/10.1016/j.robot.2016.11.007)|
|[WGRRT](planners/WGRRT)|○|Geometric waypoints guide a bidirectional kinematic tree search, followed by graph pruning, value iteration and path shortening.|[Yebin Wang, Devesh K. Jha, and Yukiyasu Akemi, “A two-stage RRT path planner for automated parking,” IEEE International Conference on Automation Science and Engineering, 2017.](https://doi.org/10.1109/COASE.2017.8256153)|

### Numerical optimization

|Planner|Survey|Mechanism|Publication|
|---|:---:|---|---|
|[AnytimePSRO](planners/AnytimePSRO)|×|It refines trajectories within pose trust regions using triangle-area constraints and retains the lowest-cost candidate found so far.|[Xiaoming Chen et al., “An anytime trajectory optimizer for accurately parking an autonomous vehicle in tiny spaces,” IEEE Transactions on Vehicular Technology, 2025.](https://doi.org/10.1109/TVT.2025.3539446)|
|[ArtRef](planners/ArtRef)|○|An auxiliary reference guides receding-horizon planning without a hard terminal pose constraint.|[Hongjiu Yang et al., “Artificial Reference-Based Terminal-Free NMPC for Autonomous Parking Among Irregularly Placed Vehicles,” IEEE Transactions on Automation Science and Engineering, 2026.](https://doi.org/10.1109/TASE.2026.3680207)|
|[BOMP](planners/BOMP)|○|A pseudospectral optimal control problem uses dual certificates from a lower-level separation problem to enforce obstacle clearance.|[Shenglei Shi et al., “A bilevel optimal motion planning (BOMP) model with application to autonomous parking,” International Journal of Intelligent Robotics and Applications, 2019.](https://doi.org/10.1007/s41315-019-00109-z)|
|[CaoNeighbor](planners/CaoNeighbor)|○|The optimizer queries nearby obstacles and updates its collision constraints as the trajectory changes.|[Yongxing Cao et al., “Optimization-Based Automated Parking Trajectory Planning in Unstructured Environments with Efficient Obstacle Query,” IEEE Transactions on Intelligent Transportation Systems, 2025.](https://doi.org/10.1109/TITS.2025.3605300)|
|[CubicSDO](planners/CubicSDO)|○|Direct collocation optimizes the maneuver and its duration using cubic polynomials.|[Bai Li et al., “Time-Optimal Maneuver Planning in Automatic Parallel Parking Using a Simultaneous Dynamic Optimization Approach,” IEEE Transactions on Intelligent Transportation Systems, 2016.](https://doi.org/10.1109/TITS.2016.2546386)|
|[FanMSDF](planners/FanMSDF)|○|Vertex-to-edge tests in both directions separate the vehicle and each polygon.|[Jiayu Fan et al., “Exact Obstacle Avoidance for Autonomous Vehicles in Polygonal Domains,” IEEE Transactions on Systems, Man, and Cybernetics: Systems, 2024.](https://doi.org/10.1109/TSMC.2024.3412172)|
|[H_OBCA](planners/H_OBCA)|○|A hybrid A\* search initializes trajectory optimization with dual constraints enforcing separation between the vehicle and obstacles.|[Parking algorithm — Xiaojing Zhang et al., “Autonomous parking using optimization-based collision avoidance,” IEEE Conference on Decision and Control, 2018.](https://doi.org/10.1109/CDC.2018.8619433)<br><br>[Dual formulation — Xiaojing Zhang, Alexander Liniger, and Francesco Borrelli, “Optimization-based collision avoidance,” IEEE Transactions on Control Systems Technology, 2021.](https://doi.org/10.1109/TCST.2019.2949540)|
|[HuaTunnel](planners/HuaTunnel)|×|Circular tunnels bound the trajectory during exterior-penalty optimization.|[Bikang Hua et al., “A Lightweight Optimal Trajectory Planning for Smart Summon in Highly Complex and Irregular Parking Lot Scenarios,” IEEE Transactions on Intelligent Transportation Systems, 2024.](https://doi.org/10.1109/TITS.2024.3358380)|
|[HullLocal](planners/HullLocal)|○|One separating plane per obstacle protects the convex hull of adjacent vehicle poses.|[Jiayu Fan et al., “Interval-wise Collision Avoidance for Autonomous Vehicles in Polygonal Domains,” IEEE Transactions on Vehicular Technology, 2026.](https://doi.org/10.1109/TVT.2026.3736614)|
|[HyperplaneOCP](planners/HyperplaneOCP)|×|An optimal control problem places separating hyperplanes between the vehicle polygon and each obstacle.|[Jiayu Fan, Nikolce Murgovski, and Jun Liang, “Efficient optimization-based trajectory planning for unmanned systems in confined environments,” IEEE Transactions on Intelligent Transportation Systems, 2024.](https://doi.org/10.1109/TITS.2024.3436045)|
|[IndirectOCP](planners/IndirectOCP)|○|The planner solves a state–costate boundary value problem to balance maneuver duration and obstacle proximity.|[Edoardo Pagot et al., “Fast planning and tracking of complex autonomous parking maneuvers with optimal control and pseudo-neural networks,” IEEE Access, 2023.](https://doi.org/10.1109/ACCESS.2023.3330431)|
|[IPDDP](planners/IPDDP)|○|Primal–dual interior-point differential dynamic programming updates an initially infeasible trajectory.|[Andrei Pavlov et al., “Interior Point Differential Dynamic Programming,” IEEE Transactions on Control Systems Technology, 2021.](https://doi.org/10.1109/TCST.2021.3049416)|
|[LIOM](planners/LIOM)|○|The optimizer builds safe corridors for vehicle-covering discs and iteratively penalizes residuals in the motion and geometry equations.|[Bai Li et al., “Optimization-based trajectory planning for autonomous parking with irregularly placed obstacles: A lightweight iterative framework,” IEEE Transactions on Intelligent Transportation Systems, 2022.](https://doi.org/10.1109/TITS.2021.3109011)|
|[PointGap](planners/PointGap)|○|Two parallel planes bound a separating gap at each configuration.|[Jiayu Fan et al., “Efficient Collision Avoidance for Autonomous Vehicles in Polygonal Domains,” IEEE Transactions on Transportation Electrification, 2025.](https://doi.org/10.1109/TTE.2024.3480141)|
|[ReducedSeed](planners/ReducedSeed)|×|A reduced initialization recovers the time step before the full trajectory solve.|[Yuqing Guo et al., “Down-Sized Initialization for Optimization-Based Unstructured Trajectory Planning by only Optimizing Critical Variables,” IEEE Transactions on Intelligent Vehicles, 2023.](https://doi.org/10.1109/TIV.2022.3163335)|
|[RITP](planners/RITP)|○|Differential flatness enables iterative polynomial path optimization with collision-driven reweighting, followed by a quintic timing law.|[Zhouheng Li et al., “A rapid iterative trajectory planning method for automated parking through differential flatness,” Robotics and Autonomous Systems, 2024.](https://doi.org/10.1016/j.robot.2024.104816)|
|[SE2_NMPC](planners/SE2_NMPC)|○|A nonlinear predictive control formulation optimizes the time step and vehicle states using rotation-aware heading differences.|[Christoph Rösmann, Artemi Makarow, and Torsten Bertram, “Online motion planning based on nonlinear model predictive control with non-Euclidean rotation groups,” European Control Conference, 2021.](https://doi.org/10.23919/ECC54610.2021.9654872)|
|[SigPark](planners/SigPark)|×|A chance constraint bounds acceleration under additive uncertainty during time optimization.|[Tianhao Liu et al., “Chance-Constrained Trajectory Optimization for Automatic Parking Based on Conservative Approximation,” IEEE Transactions on Vehicular Technology, 2024.](https://doi.org/10.1109/TVT.2023.3342421)|
|[STC](planners/STC)|×|The planner constructs fixed safe corridors around the initial path and constrains vehicle-covering discs to those corridors during optimization.|[Bai Li et al., “Maneuver planning for automatic parking with safe travel corridors: A numerical optimal control approach,” European Control Conference, 2020.](https://doi.org/10.23919/ECC51009.2020.9143786)|
|[SuGlobal](planners/SuGlobal)|○|Path smoothing by direction precedes a global trajectory optimization with triangle-area constraints.|[Dongxu Su et al., “Hierarchical optimal planning and real-time tracking of parking trajectories based on risk field,” Control Engineering Practice, 2025.](https://doi.org/10.1016/j.conengprac.2025.106423)|
|[TDR_OBCA](planners/TDR_OBCA)|○|A time profile and distance-based dual initialization seed a nonlinear trajectory optimization with dual collision constraints.|[Runxin He et al., “TDR-OBCA: A reliable planner for autonomous driving in free-space environment,” American Control Conference, 2021.](https://doi.org/10.23919/ACC50511.2021.9483020)|
|[TriangleArea](planners/TriangleArea)|○|A minimum-time optimal control problem uses triangle-area inequalities to separate vehicle and obstacle polygons.|[Bai Li and Zhijiang Shao, “A unified motion planning method for parking an autonomous vehicle in the presence of irregularly placed obstacles,” Knowledge-Based Systems, 2015.](https://doi.org/10.1016/j.knosys.2015.04.016)|
|[VPF](planners/VPF)|○|Virtual protection frames and corner connectors approximate the swept vehicle footprint between adjacent trajectory samples.|[Zhiming Zhang et al., “A guaranteed collision-free trajectory planning method for autonomous parking,” IET Intelligent Transport Systems, 2021.](https://doi.org/10.1049/itr2.12028)|

## Implementation adaptations

The [configuration guide](protocol/README.md#settings-and-adaptations-by-planner) links each implementation to its defaults, numerical overrides, repeat count, task-specific stage and collision samples. The [survey calculations](survey/README.md) report the 38 implementations linked to the 167 studies from these same trial records.

The [source papers](#methods-and-publications) describe the planning mechanisms. The table below records how each implementation handles these tasks. Each row links to the executable planner. The same vehicle limits, physical footprint and 1 cm planning allowance apply on every map. Settings were chosen on these twelve tasks to help the methods return usable motions and then held fixed across the maps. These results measure the implementations under those settings.

Each planner directory describes the source mechanism, the steps used to adapt it to these tasks and the stopping rules. The links below open those directories.

**HA&#42; front end** identifies methods that run hybrid A* search separately for each call, including the swept-body check for a complete route. **400 poses** identifies the uniform time mesh used to check optimization outputs. Other methods submit their own discrete poses. See the [settings](protocol/selected_settings.json), [search settings](protocol/shared_search.json) and [mesh registry](scoring/mesh_methods.json).

|Planner|Survey|HA&#42; front end|400 poses|Implementation on these tasks|
|---|:---:|:---:|:---:|---|
|[BetaPark](planners/BetaPark)|○|Yes|No|Supply a freshly generated arc chain to the spline stage and preserve direction changes. Check the resulting trajectory at its native samples. If a run permits no positive spline spacing above the numerical cutoff, report a fit failure.|
|[BiRRT_HC](planners/BiRRT_HC)|○|No|No|Use a curvature-rate parameter of 0.17857 and retain native curvature for path timing. Apply the common body allowance once.|
|[BiRRT_HCR](planners/BiRRT_HCR)|×|No|No|Use a curvature-rate parameter of 1.5 and check collisions every 0.04 m. Evaluate the native curvature law when assigning speed.|
|[CC_PRM](planners/CC_PRM)|○|No|No|Use up to 30,000 roadmap nodes, 24 neighbors and an endpoint sampling bias of 0.35. Pass native curvature to the timing stage.|
|[LamirauxSmooth](planners/LamirauxSmooth)|○|Yes|No|Supply the geometric guide at 0.3 m spacing. Apply canonical continuous-steering connections and shortcut attempts to this guide.|
|[LaumondRS](planners/LaumondRS)|○|Yes|No|Supply the geometric guide at 0.3 m spacing. Fit connections recursively. Sample shortcuts within the refinement allowance, reserving 10% of the active deadline for returning the path, capped at one second.|
|[RTR_TTS](planners/RTR_TTS)|×|No|No|Allow 60 s for the geometric route and 35 s for subdivision. Sample collision checks at 0.05 m and output at 0.03 m.|
|[Sinusoid_RTR](planners/Sinusoid_RTR)|○|No|No|Use the rotation–translation guide for obstacle routing. Limit the steering parameter to 0.98 and subdivide before applying the common path clock.|
|[WadaPPR](planners/WadaPPR)|○|No|No|Approximate the region by sampling radii and entry headings and solving the connecting geometry. Retain the requested steering holds. The additional internal margin is 0.041 m.|
|[AntiY](planners/AntiY)|×|No|No|Use one deterministic search configuration across the twelve maps. Test candidate connections with the common vehicle and static polygons. The search adds 0.14 m per side to the common planning envelope and restricts steering to 0.60 rad.|
|[BackCC](planners/BackCC)|○|Yes|No|Use a freshly computed path as the input to the continuous-curvature construction in Sections IV-C and IV-D. The common controller executes the result.|
|[BicchiTangents](planners/BicchiTangents)|×|No|No|Construct arcs for the common turning radius and sample the output at 0.02 m. Time connected arcs in each direction as a single run.|
|[BL_Dijkstra](planners/BL_Dijkstra)|○|No|No|Use the benchmark rear axle and steering bounds when propagating the six actions. Export the resulting poses in gear order for path timing.|
|[DirectMap](planners/DirectMap)|○|No|No|Build the action tables from the rear-axle bicycle model. Index seven steering levels at 0.25 m and 5 degrees and refine the terminal connection. The search adds 0.13 m per side to the common planning envelope.|
|[GearQP](planners/GearQP)|○|Yes|Yes|Replace the mining truck with the benchmark car and supply a freshly searched route to the speed and gear stages.|
|[GHATarget](planners/GHATarget)|×|No|Yes|Apply the truck model to the benchmark passenger car. Evaluate up to 200 target candidates with distinct forward and reverse actions, then refine only the selected candidate on the common mesh. The search adds 0.096 m per side and penalizes intermediate gear runs below 0.6 m. The optimizer imposes no minimum run length.|
|[GuoStrategy](planners/GuoStrategy)|○|No|No|Fix the target bay and evaluate static maneuvers within the first feasible strategy. Moving-obstacle prediction and waiting fall outside these tasks. The internal clearance margin is 0.077 m beyond the planning envelope.|
|[HA&#42;+CG](planners/HA_CG)|○|Yes|Yes|Smooth a coarse path with conjugate gradients. Refine between the coarse anchors on a 400-vertex mesh, fixing endpoints and reversals. Retain the search path if neither pass supplies an accepted change. Native success means a path is available. Construct the time profile from the returned geometry.|
|[HJBA](planners/HJBA)|○|No|No|Construct the task-specific reachable set and draw safe candidates in the prescribed quadrant. Parallel bays use both approach phases. Run bidirectional branches with up to 12 workers.|
|[IMPlanner](planners/IMPlanner)|○|No|No|Build the field from the full static map on the planner clock. Query a four-by-two disc cover. No streaming sensor updates are simulated.|
|[JuniorCG](planners/JuniorCG)|×|Yes|Yes|Apply the Junior free-space smoothing stage to a freshly searched route. Exclude the road-driving stack and check the fitted trajectory at 400 configurations. The internal margin is 0.0002 m.|
|[OSEHS](planners/OSEHS)|○|No|No|Sample 24 circle directions. Decrease the step factor from 0.5 to 0.0625 and enforce a minimum step of 0.015 m.|
|[PrAC](planners/PrAC)|○|No|No|Use the Section V lattice in SE(2) with forward and reverse Reeds–Shepp transitions. The reusable lattice contains no task data. The higher-order example in the paper uses a different state space.|
|[RRTStarConnect](planners/RRTStarConnect)|○|No|No|Use the shared vehicle turning radius and body footprint for tree connections. Retain the original arc joins within each direction run.|
|[StateRoadmap](planners/StateRoadmap)|○|No|No|Construct a common guide layout in start and goal coordinates. Estimate feasible intervals numerically and allow the search to choose their order.|
|[TEB](planners/TEB)|○|Yes|Yes|Build an initial finite-rate band from the search arcs, with stops at reversals. Use weights of 100,000,000 for actuator limits, 1,000,000 for dynamics and 100,000 for obstacles, with ten LM iterations per configured stage. The band update uses a bounded Levenberg–Marquardt iteration. An incumbent denotes a feasible band, with no claim of stationary convergence.|
|[WGRRT](planners/WGRRT)|○|No|No|Add 100 nodes per stage up to 500, using an 8 m neighborhood for the waypoint graph. Check the full swept path and terminal pose before saving an improvement. Time the resulting circular primitives by direction run.|
|[AnytimePSRO](planners/AnytimePSRO)|×|Yes|Yes|Use 400 poses and a minimum interval of 0.001 s. Allow ten outer updates, retaining a completed incumbent during refinement.|
|[ArtRef](planners/ArtRef)|○|Yes|Yes|Initialize from a freshly computed coarse route. Submit the planner's simulated motion on the 400-point mesh for separate execution by the common tracker.|
|[BOMP](planners/BOMP)|○|Yes|Yes|Warm-start both the trajectory and separation variables. Keep 31 pseudospectral nodes and interpolate to 400 uniformly timed obstacle checks.|
|[CaoNeighbor](planners/CaoNeighbor)|○|Yes|Yes|Use the Section V refinement stage with a fresh hybrid A\* search and its speed profile in place of the paper's front end.|
|[CubicSDO](planners/CubicSDO)|○|Yes|Yes|Use 133 elements with three intervals per element and shared endpoints, giving 400 uniformly timed configurations. The area tolerance is 0.028 m².|
|[FanMSDF](planners/FanMSDF)|○|Yes|Yes|Use a freshly computed seed to choose a local projection frame for each vehicle–obstacle pair. Time replaces the road coordinate to accommodate reversals.|
|[H_OBCA](planners/H_OBCA)|○|Yes|Yes|Use the buffered vehicle polygon with zero additional optimizer gap. Initialize the dual collision constraints along the guide and leave the final steering angle free.|
|[HuaTunnel](planners/HuaTunnel)|×|Yes|Yes|Substitute a freshly searched route for the paper's graph search. Accumulate the tunnel residuals of the eight covering discs.|
|[HullLocal](planners/HullLocal)|○|Yes|Yes|Constrain both sets of vehicle corners against all obstacle vertices on each of the 399 intervals.|
|[HyperplaneOCP](planners/HyperplaneOCP)|×|Yes|Yes|Initialize the separating planes on a rate-bounded search path starting with straight wheels. Use 399 intervals, a free final steering angle and a 90 s native solver CPU limit.|
|[IndirectOCP](planners/IndirectOCP)|○|Yes|Yes|Fix the initial steering angle to zero in the boundary-value problem and leave terminal steering free. Stretch the gear-run starting profile by 1.15 and use barrier parameters 0.1 and 0.003.|
|[IPDDP](planners/IPDDP)|○|Yes|Yes|Apply the infeasible-start formulation to a freshly computed seed, benchmark car and static polygons. Only a successful solver return qualifies.|
|[LIOM](planners/LIOM)|○|Yes|Yes|Use a 4 × 2 disc cover and local corridors. When hybrid A\* search returns a partial route, count the paper’s two-dimensional completion in stage one.|
|[PointGap](planners/PointGap)|○|Yes|Yes|Fit an independent plane direction and midpoint for each pose and obstacle. Check all vehicle corners and polygon vertices.|
|[ReducedSeed](planners/ReducedSeed)|×|Yes|Yes|Start from a single freshly generated route. Apply the reduced initialization and a triangle-area formulation without enumerating alternative homotopy classes.|
|[RITP](planners/RITP)|○|Yes|Yes|Fit separate forward and reverse segments with a maximum polynomial degree of 20. Retain the time law generated after the geometry update and the wheel angle at arrival. Six independent endpoint conditions determine the six speed-law coefficients analytically. The positive construction flag records the equality solve and limit checks.|
|[SE2_NMPC](planners/SE2_NMPC)|○|Yes|Yes|Initialize 399 intervals with a finite-rate steering profile. Use the rear axle, wrapped heading differences, a straight-wheel departure and a stationary goal with free steering.|
|[SigPark](planners/SigPark)|×|Yes|Yes|Use deterministic quadrature for the acceleration chance constraint. Check obstacle separation on the common fixed map and supply a fresh initial trajectory for each task. The area tolerance is 0.025 m².|
|[STC](planners/STC)|×|Yes|Yes|Fit corridors to a 4 × 2 vehicle cover, using 0.03 m expansion steps and a 3 m extent. Keep these corridors fixed during the solve.|
|[SuGlobal](planners/SuGlobal)|○|Yes|Yes|Evaluate the global planning layer with a freshly computed seed and the common tracker. The paper's separate dynamic risk-field tracker is outside this comparison.|
|[TDR_OBCA](planners/TDR_OBCA)|○|Yes|Yes|Use a strictly positive separation parameter of 0.000001 in the dual formulation with the common body allowance. MATLAB quadprog supplies the initial speed profile. The main nonlinear program uses CasADi, IPOPT and MA57.|
|[TriangleArea](planners/TriangleArea)|○|Yes|Yes|Eliminate explicit corner variables, retain the native area margin of 0.01 and apply no additional distance margin beyond the buffered body.|
|[VPF](planners/VPF)|○|Yes|Yes|Initialize from a rest-to-rest profile on each gear run. Limit jerk to 0.6 m/s³ and maneuver duration to 80 s. Check the corner connectors between consecutive protection frames after the solve.|

## Run and verify

### Evidence for each attempt

The public [trial archives](results/evidence) contain one ZIP per planner. Each attempt has a MATLAB output and a timing and status record. Each admitted attempt also includes the NMPC commands, including runs with contact. The [archive index](results/evidence/portable_index.json) distinguishes original MAT files from portable copies where local working directories and solver-library paths are replaced by a dot. The TDR-OBCA speed QP settings are stored as fields with their original values, so inspecting the record does not require the MATLAB options class. The recorded hashes in the trial ledger refer to the measurement files. The index supplies the hashes of the distributed copies.

Use [all trial records](results/trials400.json) as the denominator for planning success. The solver flag file includes only calls with a recorded diagnostic. Missing counters or flags cannot establish how many steps ran. The [measurement notes](protocol/measurements.md) explain the source hashes, deadline returns and the [coverage diagnostics](results/interpretation.json). Replay uses the archived outputs. Start a fresh run in a separate directory for new timings and file receipts.

Follow [the replay instructions](SETUP.md#replay-the-recorded-trials) to inspect a planner or check the full set. Replaying a recorded drive checks what the vehicle did under those commands. Running the planner again measures a new wall time and can change the number of iterations completed before a deadline.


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

The first check verifies file hashes, the planner registry, trial identifiers, cost components, case minima, losses and the tables on this page. The replay check drives the simulated vehicle with the recorded closed-loop NMPC commands for [available replay examples](results/examples) at steps of at most 1 ms and checks scores and final pose errors. To inspect one example, replay its recorded commands. To recompute the controls, build the tracking library and use `--retrack`.

~~~sh
python scoring/evaluate.py results/examples/HA_CG_01_01.mat
python scoring/build_nmpc.py
python scoring/evaluate.py results/examples/HA_CG_01_01.mat --retrack
~~~

### Run a planner

Follow [SETUP.md](SETUP.md) for the MATLAB environment, CasADi interface, HSL library and compiled modules. In a configured MATLAB session, run the following command at the repository root.

~~~matlab
[result, receipt] = RunAndExport('HA_CG',1,1,'runs');
~~~

After building the tracking library, use Python from the same directory to score the returned plan and save a replay file.

~~~sh
python scoring/evaluate.py runs/receipts/HA_CG_01_01.json --archive runs/example.mat --out runs/score.json
~~~

For a complete experiment, use the [Windows batch command](SETUP.md) or start the steps below in a configured MATLAB session. Use a new run directory.

~~~matlab
CheckPlannerSetup();
RunCampaign('../parking-run');
ExportBatch('../parking-run');
~~~

Run the evaluator and assemble the 12 case tables and the overall table from the same records.

~~~sh
python results/audit_fresh.py --run ../parking-run
python scoring/fresh_batch.py --native ../parking-run/native --receipts ../parking-run/receipts --out ../parking-run/evaluated
python results/release_fresh.py --run ../parking-run --out ../parking-release
python results/workbook.py --stage ../parking-release
~~~

The [registry](protocol/evaluated_methods.json) specifies 39 deterministic and 11 randomized methods. Each of the 4,428 calls has a unique planner, case and trial key. The release checks require the complete set of native records, matching sources and receipt digests. A missing call, execution exception or changed input blocks publication.

See the [license](LICENSE) and the component notices in the planner folders.

### Data behind the figures and tables

[Trial records](results/trials400.json) retain the original planner timings, inputs to the cost function and counts for both contact checks. [Method records](results/methods.json) supply the categories, citations and review membership. Each scored trial includes signed final coordinate errors and absolute wrapped heading error. Each admitted trial records whether execution stopped early. The Boolean `scored` identifies the rows with execution metrics. The [replay examples](results/examples) retain the reference, native direction schedule for paths, submitted collision poses and applied controls. The workbook and the README share the same results.

The [release manifest](results/release_manifest.json) binds the recorded calls to their measurement environment and to the public source tree. The verifier checks the planner code hashes for every entry, the effective settings and repeat counts, the scoring files and the vehicle model. The recorded trial hashes identify the original files. A new measurement has its own wall times and file hashes.

Run `python results/build_readme.py` to regenerate this page. With Matplotlib installed, `python figures/draw_cases.py` regenerates the twelve current case plots. The [plot files](figures/data) contain the reconstructed path (x, y, heading), the full timed reference (t, x, y, heading, speed, steering), the 400 optimization poses and timestamps, and 1,501 display samples (execution time, reference speed at matched progress, tracked speed, tracked x and y). Collision counts use the original scoring grids. Run python figures/draw_overview.py to draw the survey overview from those same paths.
