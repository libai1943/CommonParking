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

## Read one trial

A trial is identified by its planner key, case number and repetition. Each case uses the same [physical vehicle](../BenchmarkConfig.m). The [planning envelope](../+cp/PlanningCase.m) adds 0.01 m on each side. Both collision checks use the physical rectangle. A contact at a submitted configuration disqualifies that plan. The executed score uses the tracked motion, including any final braking. Terminal errors have no dead band. Neither an unreturned plan nor a rejected submission receives a zero cost.

1. Look up the trial in [the recorded calls](../results/trials400.json). A repeat uses seed 261210000 + 100 × case number + repetition. Each deterministic method has one attempt per task. The others have 30. The same seed can produce the same path on successive runs of a given trial. Distinct seeds can also yield identical outputs.
2. Check `solver_stage_s`, `seed_search_s` and `guidance_s`. Their sum is `planning_s`. The stage deadline is 100 s. For a cached input, each consuming attempt pays its full case preparation cost. Identical reads within one call incur a single charge. A fresh calculation inside the solver is already on its clock. [Task costs](shared_search.json) list the measured values.
3. Read `native_code` and `native_success` with the [solver tests](../scoring/ExportSceneReferences.m). Some wrappers include an extra quality test. The adapter checks the termination of the returned candidate and the evaluator tests the actual submission. The final open-loop decision is `success`. For a rejection, read `failure_reason`. For an admitted plan with a negative wrapper status, [the recorded flags](../results/solver_flags.json) give the native solver flag, the additional mesh test and the common collision counts. All four such calls come from PointPotentialOCP. Its [dense test](../planners/PointPotentialOCP/+ppocp/MeshCheck.m) checks the point potential at 3,193 samples. The common gate checks the rectangle at 400 submitted configurations.
4. For admitted runs, check `closed_hit_count` and `closed_frame_count`, `terminal_dx_m`, `terminal_dy_m`, `terminal_heading_error_rad` and `final_speed_mps`. [The evaluator](../scoring/local_tracking.py) computes the six components listed below. [Aggregation](../scoring/aggregate.py) takes the lowest contact-free observed cost for each case across the entire field.
5. The reported execution time, effort and loss give each solved case equal weight. Planning time includes every call. Read success and coverage alongside loss. A method with results on only one task has no score for the other eleven.

| Quantity | Field | Units or calculation |
|---|---|---|
| Time through rest | `tf_cost` | 100 × simulated seconds, including the terminal hold |
| Control effort and switches | `smoothness_cost` | Integrals of squared acceleration, steering rate weighted by speed squared, and squared steering angle, plus five per reversal |
| Executed contact | `closed_collision_penalty` | Zero for no contact, otherwise 10,000 + 1,000 × fraction of frames in contact |
| Final position | `terminal_position_penalty` | 10,000 × sum of absolute coordinate errors in metres |
| Final heading | `terminal_heading_penalty` | 10,000 × absolute wrapped error in radians |
| Tracking and progress | `tracking_penalty` | 10,000 × (absolute strip area + time-mean squared pose gap) × (1 + 10,000 × squared remaining fraction) |

The [input audit](../results/input_checks.json) reports registration by planner. Each submitted pose is checked against the reference at its mesh time, or by normalized distance for a path that received a time law. This catches a different path being submitted for the collision test. The [validation code](../scoring/local_tracking.py) checks adjacent speed and steering changes as well as the reported control values. The limits apply to the final timed motion. The search initializer is internal to planning.

The two clocks stay separate. Planning can exceed 100 s when it includes a precomputed task input. Execution time starts when tracking begins. An attempt can pass planning and subsequently incur contact or final-pose costs. With reference cost R and executed contact charge C, loss in percent is 100 × max(J − R, C) / R. Each trial pays C in full in this comparison. The reference is an observed value, with no global optimality guarantee.

## How to reproduce a method

Use [RunRawPlanner](../RunRawPlanner.m) for repeatable planner calls. Use [RunAndExport](../RunAndExport.m) for an individual reference and receipt. The [batch commands](../README.md#run-and-verify) regenerate all cases. Keep each experiment in its own output folder. Record the repository revision, dependency versions, hardware and worker count when comparing wall times.

- The source link in each row opens the actual planning entry point. The defaults link opens its configuration file or the inline settings. The displayed JSON contains the released [method overrides](selected_settings.json). An empty object leaves the method defaults and common rules in effect.
- For planners using [Tune](../+cp/Tune.m), the method defaults and benchmark defaults are followed by the JSON overrides, the grid rule and the [geometry rules](../+cp/UniformGeometryOptions.m). The [budget adapter](../+cp/ApplyBudget.m) can shorten an internal limit to the remaining stage budget. Use a fresh session with no external tuning override for the published settings.
- The [shared path](../PrepareSafeSeeds.m) uses 80% of the maximum curvature. It is checked against the physical body at 2 mm spacing with a bound on travel between samples. Its [initial profile](../+cp/GearRunTiming.m) permits jumps in curvature and steering. Algorithms that need a finite steering rate construct their own initial state or refined motion. The 400-point mesh applies to the submitted optimization configurations. A geometric optimizer such as Eta3 uses a fixed parameter clock, with a different speed profile assigned later. The [bounded initialization](../+cp/RateBoundedSeed.m) for HyperplaneOCP and SE2_NMPC includes the terminal stationary steering time required by their own boundary conditions.
- The [reference builder](../evaluation/+cpe/MakeReference.m) keeps a trajectory's own time law. For paths it dispatches on the returned geometry. The CG reconstruction has its own profile. Native curvature, circular primitives and sampled paths use their respective timing routines. The identifiers in `referenceMode` describe the adapter, while the actual geometry chooses the routine.
- HJBA uses the cached [task-conditioned reachable set](../PrepareHJBAOffline.m). NeuralFieldParking constructs its grid and neighborhood inside the solver. HOPE loads a fixed, published policy. Its [inference clock](../planners/HOPE/RunPolicy.py) includes the case map and environment reset. Model training and loading are outside that clock.

## Reading solver output and runtime

The planner clock measures wall time on the host. A deterministic call uses one MATLAB computational thread. Separate instances can run concurrently in a batch. HJBA can also use its own worker pool. Exact timings depend on process load, solvers and libraries. For timing studies on another host, start with the same task inputs, log timings for their regeneration there and run the planners under a common machine load. The released input charges apply to the released measurements.

A MATLAB solver call can end with an incumbent. The retained candidate needs its own accepted solver status and a complete motion. For example, the exporter checks the selected nonlinear program's flag for optimization, intermediate progress for the elastic band, and the 400 submitted poses for optimized paths. See [the planner dispatcher](../+cp/SolveCase.m) and [the export checks](../scoring/ExportSceneReferences.m). An invalid motion receives no execution time, cost or loss.

## Settings and adaptations by planner

The planner key is also its directory name. For HA*+CG the key is `HA_CG`. Each row identifies the input charged in addition to the timed stage, the open-loop collision samples and the settings used across the twelve maps. The 805-study collection is the source of all methods. [The main table](../README.md#overall-results) identifies the survey subset.

| Planner | Source and defaults | Calls per task | Reused input | Checks | Adaptation and settings |
|---|---|---:|---|---|---|"""
    rows = []
    for m in methods:
        p = m['planner']
        folder = root/'planners'/p
        plan, = folder.rglob("Plan.m")
        defaults = list(folder.rglob("Config.m"))
        assert len(defaults) <= 1
        src = link(plan, "Plan") + " · " + link(defaults[0] if defaults else plan, "Defaults" if defaults else "Inline")
        used = timing[p]['charged_inputs']
        charge = "HA&#42; search + check" if 'seed_search_s' in used else "Reachable set and safe poses" if 'guidance_s' in used else "None"
        label = "HA&#42;+CG" if p == 'HA_CG' else p
        grid = "400 poses" if p in mesh else "Native poses"
        note = m['adaptation'].replace("|","&#124;")
        rows.append(f"| {label} | {src} | {registry[p]} | {charge} | {grid} | {note}<br>`{settings(specific[p])}` |")
    return text + "\n" + "\n".join(rows) + "\n"

if __name__ == "__main__":
    path = here/'README.md'
    result = render().encode('utf-8')
    if '--check' in sys.argv:
        assert path.read_bytes() == result
    else:
        path.write_bytes(result)
