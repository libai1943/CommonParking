"""Build the public Markdown comparison from the published results. Python 3.12."""
from collections import defaultdict
from pathlib import Path
from statistics import fmean
from urllib.parse import quote
import csv
import json
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scoring'))
from aggregate import compare, leaderboard_key

def load(file):
    return json.loads((ROOT/file).read_text(encoding='utf-8-sig'))

FAMILIES={
    'Geometric and Analytical Construction Methods':'Geometric',
    'State-Space Sampling and Search':'Sampling and search',
    'Numerical Optimization-Based Motion Planning':'Numerical optimization',
    'Knowledge-Based Inference Methods':'Knowledge-based',
    'Simulation-Based Methods':'Simulation-based',
    'Learning-Based Methods':'Learning-based'
}
SHORT=['Open slot','Compact slot','Skewed neighbors','Angled bay','Four-car pocket','Twin pillars','End bay',
       'Post enclosure','Pillar choice','Wall-side bay','Tandem carport','Offset doorway']
DESCRIPTIONS=[
    'Two parked cars and a curb define a nominal 7.0 m parallel slot. The vehicle starts oblique to the curb.',
    'The start and goal match the first task. Shortening the nominal slot to 5.9 m reduces the space available for swinging the front end.',
    'The two neighboring vehicles are skewed relative to the bay. The rear wall limits how far the vehicle can back in while straightening.',
    'Two curbs bound an angled approach. The neighboring cars leave unequal clearance on the two sides of the entrance.',
    'Four parked vehicles form an irregular pocket. The planner must find a way into the opening while reserving room to align the body.',
    'Two staggered pillars constrain the entrance between parked cars. The vehicle must clear both pillars before it settles against the back wall.',
    'A wall and a row of vehicles border an end bay. This local layout retains five parked vehicles and one wall from TPCAP case 17.',
    'Six separate posts surround the pocket. The gaps remain open, so the path of a vehicle corner matters as much as the rear-axle path.',
    'A pillar interrupts the approach to a curbside slot. The open apron allows approaches on either side of the pillar.',
    'A side wall bounds the bay at the end of the aisle. The goal leaves about 0.51 m behind the vehicle at the back wall.',
    'The target lies behind an occupied tandem space. Four roof-support columns constrain the approach along the sides of the carport.',
    'A 3.6 m opening leads into a garage. Its centerline lies 3.0 m from the wall-side target centerline, requiring lateral repositioning inside.'
]
def display(p):return 'HA&#42;+CG' if p=='HA_CG' else p
def link(m):
    p=m['planner']
    return f'[{display(p)}](planners/{p})'
def mark(m):
    assert m['in_corpus']
    return '○' if m['in_narrative'] else '×'
def cell(x,d=3):
    if x is None:return '—'
    if x==0:return '0'
    if abs(x)<.5*10**(-d):return f'{x:.2e}'
    return f'{x:,.{d}f}'
def highlight(value,best):
    formatted=cell(value,2)
    return '**'+formatted+'**' if value is not None and value==best else formatted

def table(fields,align,items):
    def line(row):
        assert len(row)==len(fields)
        return '|'+'|'.join(str(s).replace('|',r'\|') for s in row)+'|'
    return '\n'.join([line(fields),line([{'l':'---','c':':---:','r':'---:'}[ch] for ch in align])]+[line(row) for row in items])
def clean(s):return s.replace('*',r'\*')
def papers(m):
    lines=[]
    for title,doi in zip(m['citation'].splitlines(),m['doi'].splitlines(),strict=True):
        url='https://doi.org/'+quote(doi.strip(),safe='/.-_')
        lines.append('['+clean(title)+']('+url+')')
    return '<br><br>'.join(lines)

HEADER="""# CommonParking

**73 planners · 12 parking tasks · 6,096 timed attempts**

[Scenes](#parking-scenes) · [Evaluator](#evaluator) · [Cost](#cost-of-a-contact-free-execution) · [Timing](#timing-and-repeatability) · [12 case tables](#results-by-case) · [Overall results](#overall-results) · [Methods and publications](#methods-and-publications) · [Adaptations](#implementation-adaptations) · [Run and verify](#run-and-verify) · [Download Excel](results/CommonParking.xlsx?raw=true)

CommonParking tests 73 planners on the same twelve static parking tasks. **Success** measures whether the planner returned an admissible open-loop solution. **Cost and loss** compare contact-free executions under a common controller. **Planning time** is reported separately for every attempt.

The [survey subset](survey/README.md) contains **47 planners** linked to the 167 studies reviewed in detail. A further **26** draw on the wider collection of 805. The [workbook](results/CommonParking.xlsx?raw=true) contains all 73 planners, with individual attempts below each case table.

## Parking scenes

![The twelve parking scenes in survey Figure 9, with gray obstacles, a green starting vehicle, a red goal and blue planned footprints.](figures/survey-fig9.png)

**Survey Fig. 9.** Read left to right, then top to bottom. Gray polygons are obstacles. Green and red arrows show the initial and target headings. The blue line traces the rear-axle midpoint. Translucent rectangles show the physical vehicle about every 0.8 m along an open-loop path produced by hybrid A\\* search and conjugate-gradient smoothing (HA&#42;+CG).

The [survey figure (PDF)](figures/survey-fig9.pdf) and the [case tables](#results-by-case) use the same HA&#42;+CG trial on each map. Each case plot pairs its footprints with the reference and tracked speeds.

Choose a task to see its map, maneuver and all 73 results. The [case catalog](cases/CaseCatalog.csv) lists the exact poses and scenario sources.
"""
SUMMARY="""## Overall results

**TOTAL_VALID of 6,096 calls passed the open-loop checks.** Among those accepted plans, **TOTAL_CLEAR** ran without contact. STOP_SENTENCE [Starting states](results/initial_states.json) · [Submitted poses](results/input_checks.json) · [Gear changes and stops](results/direction_audit.json)

Read **[Loss %](scoring/README.md#ranking-and-coverage)** alongside **Success**, **Cases** and **Clear**. Each case contributes the mean over its contact-free executions. These case means receive equal weight. Each loss uses the reference for that case. A low loss based on a few tasks can rank ahead of a result covering all twelve.

| Column | Meaning |
|---|---|
| Solved · Success | Accepted plans over all calls and the corresponding percentage. The 58 deterministic planners have 12 calls each. The 15 randomized planners have 360 each. |
| Cases | Number of tasks with at least one scored execution, out of 12. |
| Clear · Stalled | Contact-free executions over accepted plans, and the number stopped early by the watchdog. A stalled execution can be contact-free. |
| Plan s · Execution s | Mean planning wall time over every call, and mean simulated time to rest over cases with a score, both in seconds. |
| Mean cost · Loss % | Mean execution cost J and mean percentage loss relative to each case reference. Lower is better for both. The table is sorted by loss. |

**Survey** · ○ marks the 47 implementations whose sources include a study in the survey's 167. × marks the 26 with sources only in the wider collection of 805. Planner names link to the code.
"""
METHODS="""## Methods and publications

**Scope of the implementations.** The 30 additions are deterministic adaptations evaluated with one fixed configuration per method across all twelve tasks. Their parameters were tuned on these maps. Inclusion in this extension required at least ten admitted plans and ten contact-free executions in twelve attempts. All twelve results are reported, including rejections and contacts. These figures describe performance on the development tasks. Some implementations isolate a planning stage from a larger system. The [adaptations](#implementation-adaptations) identify the stage and any substituted inputs.

Each row identifies the motion-generation mechanism and links to the source by DOI. The family follows the main contribution of the paper. A method can use a numerical refinement step while belonging to another family. For example, HA&#42;+CG uses search to find a route and optimization to refine it. The [mesh list](scoring/mesh_methods.json) separately identifies all 40 implementations evaluated at 400 optimization configurations.

[Geometric](#geometric) · [Sampling and search](#sampling-and-search) · [Numerical optimization](#numerical-optimization) · [Knowledge-based](#knowledge-based) · [Simulation-based](#simulation-based) · [Learning-based](#learning-based)
"""
RULES="""## Evaluator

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

SEARCH_TIMES_HERE

For example, the shared search for [case 09](#case-09) takes CASE_TIME s. Each dependent attempt carries that time once, even if its own solver finishes immediately. The combined planning time can exceed 100 s.

**Run conditions.** NeuralFieldParking builds its topology on the solver clock. HOPE times the map, reset, inference and conversion. The [method guide](protocol/README.md) records the inputs, settings and solver interfaces for each implementation. Planning time is elapsed wall time on the host. A deterministic planner can return the same plan in different elapsed times. Competing processes, memory bandwidth, CPU scheduling and processor frequency affect this measurement. Randomized runs also vary with the search or policy decisions induced by the seed. A deterministic entry has one timing observation per case.

**Execution.** For a scored run, `execution_s` measures elapsed simulated time through the last physical stop. The reference clock guides tracking and can differ from elapsed simulation time. Only the chassis clock contributes to the duration term in J.

The seed is `261210000 + 100 × case_id + trial`, with indices starting at one. Some repeats coincide when a random refinement stage is never reached. Each implementation uses the same [settings](protocol/selected_settings.json) across all cases. These settings were adapted on the twelve cases. The figures and scores describe this benchmark and the recorded implementations.

[Scoring code](scoring/local_tracking.py) · [Tracker weights](scoring/tracker_settings.json) · [Reference construction](evaluation/+cpe/MakeReference.m) · [Aggregation code](scoring/aggregate.py) · [Protocol details](scoring/README.md)
"""
CASEINTRO="""## Results by case

**Ranking.** The twelve case tables and the [overall table](#overall-results) rank planners by unrounded mean **Loss %**, lowest first. Bold highlights the lowest mean loss in the table. Exact ties use higher success, then shorter mean planning time, then the planner identifier. A dash means no score. Unscored entries follow scored entries. [Ranking and coverage](scoring/README.md#ranking-and-coverage) gives an example.

**Reading a row.** Solved and Success count accepted plans over all calls. Plan s averages elapsed planning time over every call, including failures. Execution s, the five [cost components](#cost-of-a-contact-free-execution), Mean cost and Loss % average scored trials only. Open rejects counts calls rejected for contact at submitted poses. Contact runs counts accepted calls with simulated contact. Stalled counts early stops, which can overlap contact runs.

**Two examples.** In [Case 06](#case-06), SmoothBiRRT returned 24 admissible plans in 30 attempts. Four of those 24 executions touched an obstacle. The planning mean uses all 30 calls and the quality columns use 20. In [Case 09](#case-09), H_OBCA passed admission on its only call, then made contact during tracking. Its planning success is 1/1 and its quality cells show dashes.

**Case reference.** The reference above each table is the lowest-cost individual execution with no contact. A randomized planner can supply that run and still have a positive mean loss. The [workbook](results/CommonParking.xlsx?raw=true) includes individual trials below each case table.

The footprints and signed speeds use **HA&#42;+CG, trial 1** throughout. The path length follows the submitted rear-axle polyline. The blue profile is the timed reference and the dashed orange profile is the simulated response.
"""
FOOT="""## Run and verify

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
"""
def nav():
    return ' · '.join(f'[{i:02}](#case-{i:02})' for i in range(1,13))
def outline():
    return table(['01–04','05–08','09–12'],'lll',[[f'[{k+1:02} · {SHORT[k]}](#case-{k+1:02})' for k in (n,n+4,n+8)] for n in range(4)])
def main():
    dataset=load('results/trials400.json')
    methods=sorted(load('results/methods.json'),key=lambda m:(list(FAMILIES).index(m['category']),m['planner'].casefold()))
    assert len(methods)==73
    totals,refs=compare(dataset,verify=True)
    grouped=defaultdict(list)
    for r in dataset:grouped[r['case_id'],r['planner']].append(r)
    with (ROOT/'cases/CaseCatalog.csv').open(encoding='utf-8-sig',newline='') as h:
        names={int(r['id']):r['name'] for r in csv.DictReader(h)}
    total=f'{sum(bool(r["success"])for r in dataset):,}'
    admitted=[r for r in dataset if r['success']]
    if any(not isinstance(r.get('progress_stalled'),bool) for r in admitted):
        raise ValueError('Missing Boolean progress_stalled in admitted trials')
    stalled=sum(r['progress_stalled'] for r in admitted)
    pieces=[HEADER,outline()]
    total_clear=sum(not r['closed_hit_count'] for r in admitted)
    stop_note=(f'The watchdog stopped {stalled:,} executions early.' if stalled
               else 'Every admitted execution ran through its final stop.')
    overview=(SUMMARY.replace('TOTAL_VALID',total).replace('TOTAL_CLEAR',f'{total_clear:,}')
              .replace('STOP_SENTENCE',stop_note))
    details=[]
    mainrows=[]
    index={m['planner']:m for m in methods}
    min_loss=totals[0]['mean_loss_percent']
    for q in totals:
        m=index[q['planner']]
        clear=sum(r['planner']==m['planner'] and not r['closed_hit_count'] for r in admitted)
        stops=sum(r['progress_stalled'] for r in admitted if r['planner']==m['planner'])
        mainrows.append([link(m),FAMILIES[m['category']],mark(m),highlight(q['mean_loss_percent'],min_loss),
            cell(q['mean_cost']),f"{q['valid']}/{q['attempts']}",f"{q['success_fraction']:.1%}",
            f"{q['cases_with_loss']}/12",f"{clear}/{q['valid']}" if q['valid'] else '—',str(stops) if q['valid'] else '—',
            cell(q['mean_planning_s']),cell(q['mean_execution_s'])])
    overview+='\n\n'+table(['Planner','Family','Survey','Loss %','Mean cost','Solved','Success','Cases','Clear','Stalled','Plan s','Execution s'],'llc'+'r'*9,mainrows)
    overview+='\n\n[Back to scenes](#parking-scenes) · [Case tables](#results-by-case) · [Evaluator](#evaluator)'
    details.append(METHODS)
    for category,label in FAMILIES.items():
        members=[m for m in methods if m['category']==category]
        details.append('### '+label)
        details.append(table(['Planner','Survey','Mechanism','Publication'],'lcll',[
            [link(m),mark(m),clean(m['description']),papers(m)] for m in members]))
    shared=load('protocol/shared_search.json')
    mesh=load('scoring/mesh_methods.json')
    details.append("""## Implementation adaptations

The [configuration guide](protocol/README.md#settings-and-adaptations-by-planner) links each implementation to its defaults, numerical overrides, repeat count, charged input and collision samples. The [survey calculations](survey/README.md) report the 47 implementations linked to the 167 studies from these same trial records.

The [source papers](#methods-and-publications) describe the planning mechanisms. The table below records how each implementation handles these tasks. Each row links to the executable planner. The same vehicle limits, physical footprint and 1 cm planning allowance apply on every map. Settings were chosen on these twelve tasks to help the methods return usable motions and then held fixed across the maps. These results measure the implementations under those settings.

**Shared search** identifies calls charged for a stored hybrid A* search path. **400 poses** identifies the uniform time mesh used to check optimization outputs. Other methods submit their own discrete poses. See the [settings](protocol/selected_settings.json), [search records](protocol/shared_search.json) and [mesh registry](scoring/mesh_methods.json).""")
    details.append(table(['Planner','Survey','Shared search','400 poses','Implementation on these tasks'],'lcccl',[
        [link(m),mark(m),'Yes' if m['planner'] in shared['planners'] else 'No','Yes' if m['planner'] in mesh else 'No',clean(m['adaptation'])] for m in methods]))
    timing=table(['Case','HA&#42; search','Swept check','Search + check','HJBA guidance'],'crrrr',[
        [f'{i:02}']+[cell(shared[k][str(i)],5) for k in ('search_wall_s','certificate_wall_s','generation_wall_s','guidance_s')] for i in range(1,13)])
    rules=RULES.replace('SEARCH_TIMES_HERE',timing).replace('CASE_TIME',cell(shared['generation_wall_s']['9']))
    pieces.extend([rules,CASEINTRO,nav()])
    keys=['execution_s','tf_cost','smoothness_cost','terminal_position_penalty','terminal_heading_penalty','tracking_penalty']
    for i in range(1,13):
        pieces.append(f'### Case {i:02}')
        pieces.append(f'**{names[i].replace(" - "," · ")}.** {DESCRIPTIONS[i-1]}')
        pieces.append(f'![Case {i:02}. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-{i:02}.png)')
        allvalid=[r for r in dataset if r['case_id']==i and r['success']]
        ref=refs.get(i)
        if ref is None:
            note="**Case reference cost —** · No execution qualified for scoring."
        else:
            win=next(r for r in allvalid if r['planner']==ref['planner'] and r['trial']==ref['trial'])
            assert win['scored'] and win['open_hit_count']==win['closed_hit_count']==0
            note=f"**Case reference cost {cell(ref['cost'])}** · {display(ref['planner'])}, trial {ref['trial']}."
        pieces.append(note)
        lines=[]
        for m in methods:
            attempts=grouped[i,m['planner']]
            valid=[r for r in attempts if r['success']]
            assert len(attempts)==m['trials']
            scored=[r for r in valid if r['scored']]
            def mean(k):return fmean(r[k] for r in scored) if scored else None
            loss=mean('loss_percent')
            success=len(valid)/len(attempts)
            seconds=fmean(r['planning_s'] for r in attempts)
            stats=[cell(mean(k)) for k in keys]
            counts=[str(sum(t.get('open_hit_count',0)>0 for t in attempts)),
                    str(sum(t['closed_hit_count']>0 for t in valid)) if valid else '—',
                    str(sum(t['progress_stalled'] for t in valid)) if valid else '—']
            key=leaderboard_key(m['planner'],loss,success,seconds)
            lines.append((key,[display(m['planner']),FAMILIES[m['category']],loss,cell(mean('total_cost')),
                f'{len(valid)}/{len(attempts)}',f'{success:.1%}',cell(seconds),*stats[:3],*counts,*stats[3:]]))
        ranked=[v for _,v in sorted(lines,key=lambda item:item[0])]
        lowest=ranked[0][2]
        for row in ranked:row[2]=highlight(row[2],lowest)
        pieces.append(table(['Planner','Family','Loss %','Mean cost','Solved','Success','Plan s','Execution s','100T','Smooth','Open rejects','Contact runs','Stalled','Final XY','Final yaw','Track'],'ll'+'r'*14,ranked))
        pieces.append(f'[Case data](cases/Case{i:02}.mat) · [Plot data](figures/data/HA_CG_{i:02}_01.npz) · [Cost key](#cost-of-a-contact-free-execution) · [Overall results](#overall-results) · [All scenes](#parking-scenes)'+(f' · [Next case](#case-{i+1:02})' if i<12 else ''))
    pieces.extend([overview,*details,FOOT])
    return '\n\n'.join(p.strip() for p in pieces)+'\n'

if __name__=='__main__':
    text=main()
    if '--check' in sys.argv:
        if text!=(ROOT/'README.md').read_text(encoding='utf-8'):raise ValueError('README is out of sync')
        print('README matches the method registry, trial records and case catalog.')
    else:(ROOT/'README.md').write_bytes(text.encode('utf-8'))
