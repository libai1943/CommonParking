"""Write the public settings index from the same registries used by the benchmark."""
from pathlib import Path
import json
import sys

here = Path(__file__).resolve().parent
root = here.parent
def load(name):
    return json.loads((root/name).read_text(encoding="utf-8-sig"))
def link(file, label):
    path = file.relative_to(root).as_posix()
    return f"[{label}](../{path})"
def settings(raw):
    return json.dumps(raw, ensure_ascii=False, sort_keys=True, separators=(", ", ": ")).replace("|", "&#124;")

def render():
    methods = load("results/methods.json")
    registry = {m["planner"]: m["trials"] for m in load("protocol/evaluated_methods.json")}
    specific = load("protocol/selected_settings.json")
    timing = load("protocol/timing.json")
    mesh = set(load("scoring/mesh_methods.json"))
    assert set(specific) == set(registry) == set(timing) == {m["planner"] for m in methods}
    text = """# Running the comparison

[Benchmark and results](../README.md) · [Install dependencies](../SETUP.md) · [Evaluation equations](../scoring/README.md) · [Survey calculations](../survey/README.md)

## Trace a method to its source

The [paper-to-code index](literature_map.csv) records the source IDs, published titles, DOI identifiers, PDF page numbers, implementation files and scope of inspection for each registered planner. Multiple source fields are paired in order across the row. Page numbers start at the first page of the source PDF.

## Read one trial

Identify an attempt by planner, case and repetition. Each case uses the same [physical vehicle](../BenchmarkConfig.m). The [planning envelope](../+cp/PlanningCase.m) adds 0.01 m on each side. Both collision checks use the physical rectangle. A contact at a submitted configuration disqualifies that plan. Any contact during execution preserves planning success and excludes that execution from scoring.

1. Look up the trial in [the recorded calls](../results/trials400.json). A repeat uses seed 261210000 + 100 × case number + repetition. Each deterministic method has one attempt per task. The others have 30. The same seed can produce the same path on successive runs of a given trial. Distinct seeds can also yield identical outputs.
2. Read the measured first stage in seed_search_s or guidance_s, and the final or only interval in solver_stage_s. The intervals sum to planning_s. Every attempt runs from the case inputs. Each stage has its own 100 s wall-time limit, so a valid two-stage attempt may exceed 100 s in total. The [clock inventory](timing.json) describes each split.
3. Read `native_code` and `native_success` with the [solver tests](../scoring/ExportSceneReferences.m). The adapter checks the termination status of the returned candidate. The common collision test uses the submitted vehicle footprints. Consult [solver flags](../results/solver_flags.json) for the distinction. The final open-loop decision is `success`. A rejection includes a `failure_reason` and has no execution score.
4. Check `scored`. An admitted run qualifies for quality comparison if `closed_hit_count` is zero. Every other run retains its planning time and admission status. Only a scored run has an execution duration, final pose errors, component costs, total cost and loss.
5. [Aggregation](../scoring/aggregate.py) includes every attempt in planning time. Execution metrics first average scored trials within a case and then weight cases with at least one score equally. Interpret loss with the number of cases contributing.

## How a submitted motion is executed

**Path timing.** The [reference builder](../evaluation/+cpe/MakeReference.m) keeps a trajectory's own timestamps, including explicit pauses. For a pure path it selects a clock from the submitted geometry. [The settings](selected_settings.json) list explicit `referenceMode` labels where supplied.

| Mode | Time assignment |
|---|---|
| `continuous_gear_runs` | [Circular arcs](../evaluation/+cpe/CircularPathClock.m) share a minimum-time, rest-to-rest longitudinal profile over each uninterrupted direction of travel. At an arc join within a run, the geometric steering target can jump while the vehicle continues moving. Starting with straight wheels and turning at a reversal take time when needed. The clock uses at least 30,001 samples, with mean spacing at most 20 ms, and retains phase boundaries. |
| `bounded_native_curvature` | [Native curves](../scoring/evaluation_timing/+parking/CurvatureTiming.m) use local steering-rate speed limits and forward and backward acceleration passes. Curvature discontinuities within a run preserve its direction of travel. |
| `bounded_sampled_curvature` | [Sampled paths](../scoring/evaluation_timing/+parking/SampledCurvatureTiming.m) retain the submitted pose interpolation in distance. The speed limits use changes in steering per metre, with zero speed at reversals. |
| `cg_curvature` | [HA&#42;+CG](../planners/HA_CG/+hacg/Profile.m) assigns a speed profile to each curvature-refined run, respecting steering rate, acceleration and braking. |

**Open loop.** The [input checks](../results/input_checks.json) compare the timed reference with the submitted collision poses at their mesh times or by normalized distance for retimed paths. The evaluator checks the initial state, terminal pose and speed, continuity and vehicle limits. A geometric steering jump describes a change of curvature. The bounded steering actuator determines how the front wheels move during execution.

**Driving directions.** The [segment manager](../scoring/gear_segments.py) reads one signed `gear` value per native path edge. It groups consecutive edges of the same sign and checks any `cusp_indices` against the run boundaries, including the first and last poses. The timed path must reproduce this sequence after treating speed magnitudes up to 10⁻¹⁰ m/s as zero. Each timed boundary must lie within 5 cm in planar distance and 1° in heading of its submitted pose. A trajectory uses its own signed speed, with numerical zero at 10⁻⁸ m/s. In both cases the first zero between opposite signs marks the change of direction. If consecutive samples have opposite signs, the zero crossing follows by interpolation. The next run includes any steering at rest.

**Matching progress.** The tracker starts at the given pose with zero speed and straight wheels. One nondecreasing matched time in the active run sets the feedback window, triggers the terminal solve and pairs reference and simulated states for scoring. After an update of duration h it projects locally up to 2h ahead, minimizing squared position error plus three times squared wrapped heading error. Scheduled pauses advance on the reference clock. If the rolling match advances by less than 0.2h, it can move forward by one tick when the reference poses are nearly identical or the chassis has already passed the next target along the active direction. If neither condition holds, a fixed point can still arise when the first command keeps deferring motion. When chassis speed magnitude is at most 10⁻⁴ m/s and the projection advances by at most 0.001h, the match advances by up to one tick. The update stops at the next pause or reversal and preserves the physical state. The [matching rules](../scoring/README.md#gear-by-gear-feedback) describe the `fixed_point_releases` log.

**Prediction and control.** The [C solver](../scoring/segment_nmpc.c) uses direct single shooting. A constrained iterative LQR sweep proposes control changes at block boundaries. The solver evaluates each candidate on the dense prediction grid. The nominal 2 s horizon has 2,000 prediction steps of 1 ms and 20 equal control blocks. Each block holds one acceleration and steering-rate pair for 100 prediction steps. The block cost averages the weighted squared tracking errors at its 100 predicted states. The solver sums these block costs and penalizes control magnitude and changes between commands. The five [tracking weights](../scoring/tracker_settings.json) apply to x, y, heading, signed speed and front-wheel angle. The speed is nonnegative on a forward run and nonpositive on a reverse run. Contact is evaluated on the simulated footprints after execution.

**Receding horizon.** While more than 2 s remain on the matched reference clock of the current run, the simulator applies the first block for 0.1 s. The controller then updates the match and solves again from the simulated state. It shifts the preceding commands forward as an initial guess and uses up to six iterations per window.

**Terminal solve.** With at most 2 s of reference time left, the controller checks the minimum braking time |v|/a<sub>max</sub>. If it exceeds 2 s, the controller first brakes at the maximum permitted rate until the vehicle can stop within the horizon. The controller then optimizes the terminal duration T<sub>f</sub> and the 20 control blocks together. The duration ranges from max(0.001 s, |v|/a<sub>max</sub>) to 2 s. Each block spans T<sub>f</sub>/20 and each prediction step spans T<sub>f</sub>/2,000. The remaining reference interval maps proportionally onto this grid. The controller adds T<sub>f</sub> in seconds to its objective. A separate terminal term weights the last node with ten times each of the five tracking weights. The final speed must equal zero. The position, heading and steering targets are soft.

**Duration search.** The [outer search](../scoring/fast_mpc.py) tests five evenly spaced durations over the feasible interval and the remaining reference time clipped to that interval. It brackets the best sample with its nearest available neighbors, then refines the bracket by golden-section search for at most 15 iterations or until the interval is at most 0.001 s wide. Each candidate uses up to 12 control iterations. The simulator executes the best sampled duration and its corresponding commands.

**Direction changes.** The simulator applies the entire terminal sequence once. During these blocks the pose match serves only to score the motion. Each matching tick spans one twentieth of the remaining reference time measured at entry. At the stop the next run inherits the actual vehicle position, heading and steering angle. The front wheels may finish the maneuver at any admissible angle.

**Early stop.** The watchdog commands a stop if elapsed time in a run exceeds the larger of 12 s and four times its reference duration plus 5 s before the terminal solve. This sets `progress_stalled`. The benchmark charges the actual final position and heading errors at rest, including on an early stop. It retains the open-loop decision and recorded planning time.

## Scoring and aggregation

| Quantity | Field | Units or calculation |
|---|---|---|
| Time through rest | `tf_cost` | 100 × elapsed simulated seconds through the last physical stop |
| Control effort and switches | `smoothness_cost` | Integral of squared acceleration, squared steering rate weighted by speed squared, and squared steering angle, plus 5N |
| Final position | `terminal_position_penalty` | 10,000 × sum of absolute coordinate errors in metres |
| Final heading | `terminal_heading_penalty` | 10,000 × absolute wrapped error in radians |
| Tracking and progress | `tracking_penalty` | 10,000 × (absolute strip area + time-mean squared pose gap) × (1 + 10,000 × squared remaining fraction) |

**Reversal counts.** `segment_count` counts scheduled runs. The diagnostic `executed_reversals` counts changes in the sign of simulated speeds after filtering magnitudes up to 10⁻¹⁰ m/s. For the smoothness charge, N (`gear_changes`) counts sign changes among simulated speeds of magnitude at least 0.01 m/s. A short reversal may be visible in the diagnostic and add no switch charge.

The [evaluator](../scoring/local_tracking.py) uses the matched reference progress for the strip area and pose gap. The squared gap is the squared position error plus (2.8 × wrapped heading error in radians)². The remaining fraction uses the reference distance beyond the last matched point. The time column measures physical execution, including steering at rest and braking. Solver time stays on the planning clock.

For each case, R is the lowest individual cost across the registered planners among contact-free executions. J is the sum of the five terms. Each scored trial receives Loss (%) = 100 × (J − R) / R. A single contact at any time excludes the entire execution from the reference and the averages. A dash marks an unavailable score.

## How to reproduce a method

Use [RunRawPlanner](../RunRawPlanner.m) for repeatable planner calls. Use [RunAndExport](../RunAndExport.m) for an individual reference and receipt. The [batch commands](../README.md#run-and-verify) regenerate all cases. Keep each experiment in its own output folder. Record the repository revision, dependency versions, hardware and worker count when comparing wall times.

- The source link in each row opens the actual planning entry point. The defaults link opens its configuration file or the inline settings. The displayed JSON contains the released [method overrides](selected_settings.json). An empty object leaves the method defaults and common rules in effect.
- For planners using [Tune](../+cp/Tune.m), the method defaults and benchmark defaults are followed by the JSON overrides, the grid rule and the [geometry rules](../+cp/UniformGeometryOptions.m). The [budget adapter](../+cp/ApplyBudget.m) can shorten an internal limit to the remaining stage budget. The [protective-frame limits](../planners/VPF/paper_limits.json) apply after the common VPF settings. The registered overrides apply to the method-specific configuration. Use a fresh session with no external tuning override for the published settings.
- Every call to the [common initializer](../+cp/SearchSeed.m) runs hybrid A* search anew with 80% of the vehicle curvature limit. Its swept-body test uses 2 mm spacing for a complete route. A partial seed carries no complete-route certificate. The [initial profile](../+cp/GearRunTiming.m) permits jumps in curvature and steering. HyperplaneOCP and SE2_NMPC use a [rate-bounded initial guess](../+cp/RateBoundedSeed.m).
- For the common hybrid A* initializer, use `diagnostics.stages.evidence.options` for the effective settings. The planner can also save its own defaults under `diagnostics.options.search`. [SearchSeed](../+cp/SearchSeed.m) sets five steering samples, a 0.005 m collision step and a ceiling of 200,000 expansions. Its time allowance is the smaller of 99 s and the remaining stage budget. These limits describe the search budget, not the work performed.
- The vehicle starts at rest with its wheels straight. The controller stops at the end of each run. Its terminal steering target is soft. The optimization models allow a nonzero final wheel angle within physical limits.
- Each planner receives the same map, vehicle and boundary states. Its method-specific settings are fixed across all cases.


- HJBA rebuilds [guidance](../planners/HJBA/+hjba/Guidance.m) for each trial, including the reachable set and candidate states. This time is charged separately from the branch search.
- HJBA draws its candidates from the trial seed on the client. The first feasible branch sets the second-stage deadline to the smaller of 100 s and twice the elapsed time in that stage. The worker pool collects branches until the deadline, allowing 0.25 s for return. A normal return reports collected and outstanding branch counts. If the deadline interrupts collection, the stored solution is marked native_incumbent and the counts are unavailable. Pool size and branch completion order can change the selected branch even with identical candidate samples. The archived trials used an eight-worker pool.

## Reading solver output and runtime

The serial batch measures elapsed wall time on the host. The main MATLAB process uses a single computational thread. HJBA uses a process pool for its branch search. Only one benchmark trial runs at a time. The dedicated CasADi solver subprocess, including interface conversion and solver startup, runs inside the corresponding clock.

A MATLAB solver call can end with an incumbent. The retained candidate needs its own accepted solver status and a complete motion. For example, the exporter checks the selected nonlinear program's flag for optimization, intermediate progress for the elastic band, and the 400 submitted poses for optimized paths. See [the planner dispatcher](../+cp/SolveCase.m) and [the export checks](../scoring/ExportSceneReferences.m). An open-loop rejection receives no execution time, cost or loss.

## Settings and adaptations by planner

The planner key is also its directory name. The source link gives the executable entry point. Empty overrides in the settings file leave all parameters at the values defined in the linked source. StateRoadmap uses a fixed layout of road guides in local coordinates. ArtRef requires the Python environment described in [Setup](../SETUP.md). For HA*+CG the key is `HA_CG`. Each row identifies the measured stages, the open-loop collision samples and the settings used across the twelve maps. The 805-study collection is the source of all methods. [The main table](../README.md#overall-results) identifies the survey subset.

| Planner | Source and defaults | Calls per task | Measured stages | Checks | Adaptation and settings |
|---|---|---:|---|---|---|"""
    rows = []
    for m in methods:
        p = m['planner']
        folder = root/'planners'/p
        plan = folder / f"Plan_{p}.m"
        if not plan.is_file():
            plan, = folder.rglob("Plan.m")
        defaults = list(folder.rglob("Config.m"))
        assert len(defaults) <= 1
        src = link(plan, "Plan") + " · " + (link(defaults[0], "Defaults") if defaults else link(folder, "Source settings"))
        used = timing[p]['charged_inputs']
        charge = timing[p]["notes"] if used else "Single stage"
        label = "HA&#42;+CG" if p == 'HA_CG' else p
        grid = "400 poses" if p in mesh else "Native poses"
        note = m['adaptation'].replace("|","&#124;")
        if specific[p]:
            note += f"<br>`{settings(specific[p])}`"
        rows.append(f"| {label} | {src} | {registry[p]} | {charge} | {grid} | {note} |")
    return text + "\n" + "\n".join(rows) + "\n"

if __name__ == "__main__":
    path = here/'README.md'
    result = render().encode('utf-8')
    if '--check' in sys.argv:
        assert path.read_bytes() == result
    else:
        path.write_bytes(result)
