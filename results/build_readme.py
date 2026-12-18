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
from aggregate import compare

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

**43 planners · 12 parking tasks · 5,736 timed attempts**

[Scenes](#parking-scenes) · [Overall results](#overall-results) · [Methods and publications](#methods-and-publications) · [Adaptations](#implementation-adaptations) · [Planner settings](protocol/README.md) · [Survey calculations](survey/README.md) · [Timing](#timing-and-repeatability) · [Scoring](#how-scoring-works) · [Case tables](#results-by-case) · [Run and verify](#run-and-verify) · [Download Excel](results/CommonParking.xlsx?raw=true)

CommonParking compares planning success, planning time and the quality of the executed maneuver on twelve static maps. Each planner submits a path or a timed trajectory. The benchmark checks the submitted poses, then runs the admitted motion through a common vehicle model and a feedback controller. The score uses simulated execution time. Planning time is reported separately.

## Parking scenes

![The twelve parking scenes in survey Figure 9, with gray obstacles, a green starting vehicle, a red goal and blue planned footprints.](figures/survey-fig9.png)

**Survey Fig. 9.** Read left to right, then top to bottom. Gray polygons are obstacles. Green and red arrows show the initial and target headings. The blue line traces the rear-axle midpoint. Translucent rectangles show the physical vehicle about every 0.8 m along an open-loop path produced by hybrid A\\* search and conjugate-gradient smoothing (HA&#42;+CG).

The [survey figure (PDF)](figures/survey-fig9.pdf) and the [case tables](#results-by-case) use the same HA&#42;+CG trial on each map. Each case plot pairs its footprints with the reference and tracked speeds.

Choose a task to see its map, maneuver and all 43 results. The [case catalog](cases/CaseCatalog.csv) lists the exact poses and scenario sources.
"""
SUMMARY="""## Overall results

**○** At least one source for this implementation is among the **167** studies discussed in the survey. **×** Its sources appear only in the wider collection of **805**. There are 30 planners marked ○ and 13 marked ×. Planner names open their code folders.

| Column | How to read it |
|---|---|
| Solved · Success | Valid open-loop plans divided by all attempts. The 28 deterministic planners ran once per task (12 attempts each). The 15 stochastic planners ran 30 times per task (360 attempts each). |
| Clear | Count of admitted plans whose simulated execution had no contact. The denominator is all admitted plans. An execution can be both clear and stalled. |
| Stalled | Admitted trials stopped by the progress watchdog before the terminal solve. See [tracking](#tracking-and-early-stops). |
| Plan s | Mean wall time over **all** attempts, including failures and overruns. It includes the full measured cost of any reused case-specific search, swept-body check or HJBA guidance. See [timing](#timing-and-repeatability). |
| Execution s | Simulated time from departure to the last physical stop, including braking on an early stop. Average valid trials within each case, then give solved cases equal weight. |
| Loss % | For each valid attempt, compute **100 × max(J − J<sub>best</sub>, C) / J<sub>best</sub>**. C is the full contact charge. J<sub>best</sub> is the lowest cost for an admitted execution in the same case with no contact and no early stop. Average within each case, then give equal weight to each case with a valid result. Lower is better. |
| Cases | Number of cases that contribute to mean loss. A zero loss counts. A case with no valid output contributes to the failure rate and stays out of the loss mean. |

**TOTAL_VALID of 5,736 attempts returned valid plans.** The open-loop checks rejected OPEN_REJECT submissions for contact. The [starting-state audit](results/initial_states.json) covers all 43 planners. Every scored reference starts from rest with straight front wheels. The [input checks](results/input_checks.json) compare submitted poses with the timed reference. The [direction and stopping audit](results/direction_audit.json) lists signed runs, terminal solves and measured stops for each method. The watchdog stopped **TOTAL_STALLED** executions early.
"""
METHODS="""## Methods and publications

Each row identifies the motion-generation mechanism and links to the source by DOI. The family follows the main contribution of the paper. A method can use a numerical refinement step while belonging to another family. For example, HA&#42;+CG uses search to find a route and optimization to refine it. The [mesh list](scoring/mesh_methods.json) separately identifies all 21 implementations evaluated at 400 optimization configurations.

[Geometric](#geometric) · [Sampling and search](#sampling-and-search) · [Numerical optimization](#numerical-optimization) · [Knowledge-based](#knowledge-based) · [Simulation-based](#simulation-based) · [Learning-based](#learning-based)
"""
RULES="""## How scoring works

### What counts as a solution

1. **Finish the solver stage within 100 s.** The planner must report a complete result that meets the applicable solver termination or progress criterion. A candidate left in memory after a failed solve cannot qualify on that basis alone. The [output adapter](scoring/ExportSceneReferences.m) reads the underlying solver flag when a wrapper combines convergence with a separate quality test. The trial record preserves the wrapper status and the benchmark decision. [Solver flags and dense diagnostics](results/solver_flags.json) record the underlying status when a wrapper also applies a separate quality test.
2. **Connect the prescribed poses.** The submitted start pose and the timed reference must match the task start within 10⁻⁶ in metres and radians, with starting speed within 10⁻⁶ m/s of zero. At the open-loop goal the absolute error must be at most 5 cm in each coordinate and at most 1° in wrapped heading. The final speed must be within 0.01 m/s of rest. The [validity checks](scoring/local_tracking.py) reject malformed samples, disconnected segments, impossible travel times and motion limits exceeded beyond the common numerical tolerance of 0.001 in each quantity’s SI units. The initial state has the stricter tolerances given here.
3. **Check the start and the submitted footprints.** The timed reference must start with the front wheels straight (numerical tolerance 10⁻⁶ rad). Any contact at a submitted configuration disqualifies the plan. A rejected trial contributes its planning time and receives no execution cost or loss.
4. **Track and score.** Execute an accepted reference from the prescribed pose with zero speed and steering. Contact during tracking increases cost. Only admitted runs with no executed contact and no early stop can supply a case reference.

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

The [segment manager](scoring/gear_segments.py) follows one forward or reverse run at a time. A path supplies a signed `gear` for each edge. Changes of sign define the runs and must agree with any `cusp_indices`. The timed speed signs must reproduce the native sequence. A trajectory supplies its own signed speed, with magnitudes up to 10⁻⁸ m/s treated as numerical zero. The vehicle departs from rest with straight front wheels. Its speed must have the sign of the active run or be zero.

**Matching.** The [nonlinear controller](scoring/segment_nmpc.c) tracks x, y, heading, signed speed and front-wheel angle at every prediction step. A single matched time on the active run sets the feedback window, triggers the terminal solve and pairs poses for scoring. Local projection advances monotonically. If the match stalls near a nearly stationary reference or the vehicle has already passed the next target, the [matching rule](scoring/README.md#gear-by-gear-feedback) permits a one-tick advance. If neither condition holds, the tracker can also advance the matched time by a single tick when chassis speed magnitude is at most 10⁻⁴ m/s and the projection advances by at most 0.1% of the update period. This adjustment stops at a pause or reversal, preserves the vehicle state and is recorded in `fixed_point_releases`.

**Approach.** While more than 2 s remain on the matched reference clock of the current run, the controller predicts 2,000 steps of 1 ms. It holds each acceleration and steering-rate pair for 100 steps, giving 20 control blocks. The simulator applies the first 0.1 s, updates the matched progress and solves again.

**Stop and reverse.** Once at most 2 s remain, the controller checks whether the vehicle can stop in 2 s. If necessary, it first brakes at the physical limit. It then optimizes the stopping duration and the 20 control blocks together and executes the entire sequence. The terminal duration is at most 2 s and enters the controller objective in seconds. All 2,000 prediction steps scale with it. During this sequence the pose match serves only to score execution. An additional terminal term uses ten times the five tracking weights. Final speed must be zero. The next run starts at the actual stopped pose and steering angle. The front wheels may finish at a nonzero angle.

**Stalled** counts executions marked `progress_stalled`. The watchdog commands a stop if elapsed time in the current run exceeds max(12 s, 4 × its reference duration + 5 s) before the terminal solve. The score uses the actual final pose. Early stops retain the original open-loop success classification and contribute to all execution averages. They cannot set a case reference.

### Cost of an accepted plan

**J = 100T + Smooth + Closed + Final XY + Final yaw + Track**. Open-loop checks decide eligibility. All six costs use the simulated execution, with position in metres and angles in radians. Planning time appears separately.

| Column | Contribution to J | Measurement |
|---|---|---|
| 100T | 100 × T | Elapsed closed-loop simulation time to rest, in seconds. |
| Smooth | 1 × ∫(a² + v²ω²) dt + 1 × ∫φ² dt + 5 × N | All terms use **closed-loop** motion. The symbols denote acceleration a, speed v, steering rate ω and steering angle φ. N (`gear_changes`) counts speed sign changes at magnitudes of at least 0.01 m/s. |
| Open | Eligibility check | Contact at any submitted pose excludes the plan. |
| Closed | C = 10,000 × 𝟙(q > 0) + 1,000 × q | Any executed contact incurs the step once. Additional frames increase the proportional term. |
| Final XY | 10,000 × (abs(Δx) + abs(Δy)) | Final coordinate errors relative to the task goal, evaluated at rest. |
| Final yaw | 10,000 × abs(wrap(Δθ)) | Shortest final heading error relative to the task goal. |
| Track | 10,000 × (A + G) × (1 + 10,000 r²) | Discrepancy over the recorded execution and a multiplier for the reference distance left to travel. |

**Direction counts.** The [trial records](results/trials400.json) report scheduled runs as `segment_count`. The diagnostic `executed_reversals` counts changes in speed sign after filtering numerical zeros up to 10⁻¹⁰ m/s. A short reversal can appear in the simulated motion and fall below the threshold used for N.

**Tracking.** Each simulated pose is paired with the reference at the matched progress in the active direction. Within each command, the evaluator interpolates the matched time between its two boundary values. A sums absolute triangle areas between corresponding path segments, so deviations on opposite sides cannot cancel. G is the time mean of squared position error plus (2.8 × wrapped heading error in radians)². The fraction r is the remaining reference distance beyond the last matched point divided by total reference distance.

**Examples.** One percent of executed frames in contact adds 10,010 points. A final offset of 1 mm in one coordinate adds 10 points. A heading error of 0.001 rad adds 10 points. The final pose has no tolerance band or pass/fail test.

**Reference and loss.** R is the lowest observed cost among admitted runs with no contact and no early stop. Loss (%) = 100 × [max(0, J − C − R) + C] / R. The full charge C remains in the loss even if travel is fast. Compare loss together with contact counts, early stops and case coverage.

### Timing and repeatability

**Planning.** Each attempt records **planning_s = seed_search_s + guidance_s + solver_stage_s**. The 100 s limit applies to the solver stage. An anytime solver targets the earlier of 100 s or twice the first-solution time. A solver overrun counts as unsuccessful and its measured time remains in the mean. Generic training, compilation, worker startup, policy loading, simulation and scoring are outside this clock. HJBA uses up to eight workers. HOPE runs inference on the CPU.

The [timing inventory](protocol/timing.json) covers all 43 planners. The 22 search-dependent methods pay for a complete search and its swept-body certificate. HJBA pays for the reachable set and safe candidates computed from each map and its start and goal. A measured input is charged once on each use, including repeated trials and unsuccessful calls. No cost is divided by the number of trials. Task-specific work done inside the timed solver is already included. The [case records](protocol/shared_search.json) give the input costs in seconds.

SEARCH_TIMES_HERE

For example, the shared search for [case 09](#case-09) takes CASE_TIME s. Each dependent attempt carries that time once, even if its own solver finishes immediately. The combined planning time can exceed 100 s.

**Run conditions.** NeuralFieldParking builds its topology on the solver clock. HOPE times the map, reset, inference and conversion. The [method guide](protocol/README.md) records the inputs, settings and solver interfaces for each implementation. Planning times are host wall times. Process load, numerical libraries and CPU scheduling can affect them.

**Execution.** Each admitted result reports **execution_s** through the last simulated vehicle state and **final_speed_mps** at rest. The reference clock guides tracking and can differ from elapsed simulation time. Only execution contributes to the duration term in the cost.

The seed is `261210000 + 100 × case_id + trial`, with indices starting at one. Some repeats coincide when a random refinement stage is never reached. Each implementation uses the same [settings](protocol/selected_settings.json) across all cases. These settings were adapted on the twelve cases. The figures and scores describe this benchmark and the recorded implementations.

[Scoring code](scoring/local_tracking.py) · [Tracker weights](scoring/tracker_settings.json) · [Reference construction](evaluation/+cpe/MakeReference.m) · [Aggregation code](scoring/aggregate.py) · [Protocol details](scoring/README.md)
"""
CASEINTRO="""## Results by case

Each table covers all 43 planners. **Solved** counts valid runs. **Plan s** averages elapsed planning seconds across every run. **Execution s** averages simulated time to rest for valid runs. The six cost columns, **Cost** and **Loss %** average valid runs only. **Open rejects** counts trials rejected for submitted contact. **Contact runs** counts admitted trials with at least one executed contact. **Stalled** counts early stops, which can overlap contact runs. **Contact cost** averages the full contact charge across admitted trials. A dash means no valid result. A reported zero is measured. A small nonzero number may use scientific notation.

Each reference below is an individual trial that ran without contact or an early stop. A stochastic method can supply the lowest-cost trial while its average loss remains positive. The comparison uses full precision before rounding. The [workbook](results/CommonParking.xlsx?raw=true) includes the individual trials below each case table.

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
"""
def nav():
    return ' · '.join(f'[{i:02}](#case-{i:02})' for i in range(1,13))
def outline():
    return table(['01–04','05–08','09–12'],'lll',[[f'[{k+1:02} · {SHORT[k]}](#case-{k+1:02})' for k in (n,n+4,n+8)] for n in range(4)])
def main():
    dataset=load('results/trials400.json')
    methods=sorted(load('results/methods.json'),key=lambda m:(list(FAMILIES).index(m['category']),m['planner'].casefold()))
    assert len(methods)==43
    totals,refs=compare(dataset,verify=True)
    by_name={q['planner']:q for q in totals}
    grouped=defaultdict(list)
    for r in dataset:grouped[r['case_id'],r['planner']].append(r)
    with (ROOT/'cases/CaseCatalog.csv').open(encoding='utf-8-sig',newline='') as h:
        names={int(r['id']):r['name'] for r in csv.DictReader(h)}
    total=f'{sum(bool(r["success"])for r in dataset):,}'
    nopen=sum((r.get('open_hit_count',0)>0)for r in dataset)
    admitted=[r for r in dataset if r['success']]
    if any(not isinstance(r.get('progress_stalled'),bool) for r in admitted):
        raise ValueError('Missing Boolean progress_stalled in scored trials')
    stalled=sum(r['progress_stalled'] for r in admitted)
    pieces=[HEADER,outline(),SUMMARY.replace('TOTAL_VALID',total).replace('OPEN_REJECT',str(nopen)).replace('TOTAL_STALLED',f'{stalled:,}')]
    mainrows=[]
    for m in methods:
        q=by_name[m['planner']]
        clear=sum(r['planner']==m['planner'] and r['success'] and not r['closed_hit_count'] for r in dataset)
        stops=sum(r['progress_stalled'] for r in admitted if r['planner']==m['planner'])
        mainrows.append([link(m),FAMILIES[m['category']],mark(m),f"{q['valid']}/{q['attempts']}",
            f"{q['success_fraction']:.1%}",f"{clear}/{q['valid']}" if q['valid'] else '—',str(stops) if q['valid'] else '—',cell(q['mean_planning_s']),cell(q['mean_execution_s']),cell(q['mean_loss_percent'],2),
            f"{q['cases_with_loss']}/12"])
    pieces.append(table(['Planner','Family','Survey','Solved','Success','Clear','Stalled','Plan s','Execution s','Loss %','Cases'],'llcrrrrrrrr',mainrows))
    pieces.append('[Back to scenes](#parking-scenes) · [Case tables](#results-by-case) · [How scoring works](#how-scoring-works)')
    pieces.append(METHODS)
    for category,label in FAMILIES.items():
        members=[m for m in methods if m['category']==category]
        pieces.append('### '+label)
        pieces.append(table(['Planner','Survey','Mechanism','Publication'],'lcll',[
            [link(m),mark(m),clean(m['description']),papers(m)] for m in members]))
    shared=load('protocol/shared_search.json')
    mesh=load('scoring/mesh_methods.json')
    pieces.append("""## Implementation adaptations

The [configuration guide](protocol/README.md#settings-and-adaptations-by-planner) links each implementation to its defaults, numerical overrides, repeat count, charged input and collision samples. The [survey calculations](survey/README.md) reproduce Table II from these same trial records.

The [source papers](#methods-and-publications) describe the planning mechanisms. The table below records how each implementation handles these tasks. Each row links to the executable planner. The same vehicle limits, physical footprint and 1 cm planning allowance apply on every map. Settings were chosen on these twelve tasks to help the methods return usable motions and then held fixed across the maps. These results measure the implementations under those settings.

**Shared search** identifies calls charged for a stored hybrid A* search path. **400 poses** identifies the uniform time mesh used to check optimization outputs. Other methods submit their own discrete poses. See the [settings](protocol/selected_settings.json), [search records](protocol/shared_search.json) and [mesh registry](scoring/mesh_methods.json).""")
    pieces.append(table(['Planner','Survey','Shared search','400 poses','Implementation on these tasks'],'lcccl',[
        [link(m),mark(m),'Yes' if m['planner'] in shared['planners'] else 'No','Yes' if m['planner'] in mesh else 'No',clean(m['adaptation'])] for m in methods]))
    timing=table(['Case','HA&#42; search','Swept check','Search + check','HJBA guidance'],'crrrr',[
        [f'{i:02}']+[cell(shared[k][str(i)],5) for k in ('search_wall_s','certificate_wall_s','generation_wall_s','guidance_s')] for i in range(1,13)])
    rules=RULES.replace('SEARCH_TIMES_HERE',timing).replace('TOTAL_VALID',total).replace('CASE_TIME',cell(shared['generation_wall_s']['9']))
    pieces.extend([rules,CASEINTRO,nav()])
    keys=['execution_s','tf_cost','smoothness_cost','open_hit_count','closed_collision_penalty',
          'terminal_position_penalty','terminal_heading_penalty','tracking_penalty','total_cost','loss_percent']
    for i in range(1,13):
        pieces.append(f'### Case {i:02}')
        pieces.append(f'**{names[i].replace(" - "," · ")}.** {DESCRIPTIONS[i-1]}')
        pieces.append(f'![Case {i:02}. HA&#42;+CG vehicle footprints and signed reference and tracked speeds.](figures/case-{i:02}.png)')
        allvalid=[r for r in dataset if r['case_id']==i and r['success']]
        ref=refs[i]
        win=next(r for r in allvalid if r['planner']==ref['planner'] and r['trial']==ref['trial'])
        assert win['open_hit_count']==win['closed_hit_count']==0 and not win['progress_stalled']
        note=f"**Case reference cost {cell(ref['cost'])}** · {display(ref['planner'])}, trial {ref['trial']}."
        pieces.append(note)
        lines=[]
        for m in methods:
            attempts=grouped[i,m['planner']]
            valid=[r for r in attempts if r['success']]
            assert len(attempts)==m['trials']
            stats=[cell(fmean(r[k] for r in valid),2 if k=='loss_percent' else 3) if valid else '—' for k in keys]
            stats[3]=str(sum(t.get('open_hit_count',0)>0 for t in attempts))
            stats.insert(4,str(sum(t['closed_hit_count']>0 for t in valid)) if valid else '—')
            stats.insert(5,str(sum(t['progress_stalled'] for t in valid)) if valid else '—')
            lines.append([display(m['planner']),f'{len(valid)}/{len(attempts)}',f'{len(valid)/len(attempts):.1%}',
                          cell(fmean(r['planning_s'] for r in attempts)),*stats])
        pieces.append(table(['Planner','Solved','Success','Plan s','Execution s','100T','Smooth','Open rejects','Contact runs','Stalled','Contact cost','Final XY','Final yaw','Track','Cost','Loss %'],'l'+'r'*15,lines))
        pieces.append(f'[Case data](cases/Case{i:02}.mat) · [Plot data](figures/data/HA_CG_{i:02}_01.npz) · [Cost key](#cost-of-an-accepted-plan) · [Overall results](#overall-results) · [All scenes](#parking-scenes)'+(f' · [Next case](#case-{i+1:02})' if i<12 else ''))
    pieces.append(FOOT)
    return '\n\n'.join(p.strip() for p in pieces)+'\n'

if __name__=='__main__':
    text=main()
    if '--check' in sys.argv:
        if text!=(ROOT/'README.md').read_text(encoding='utf-8'):raise ValueError('README is out of sync')
        print('README matches the method registry, trial records and case catalog.')
    else:(ROOT/'README.md').write_bytes(text.encode('utf-8'))
