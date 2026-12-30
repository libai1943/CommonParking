"""Render twelve case tables and the overall ranking from one complete trial ledger."""
from collections import defaultdict
from pathlib import Path
from statistics import fmean
import csv
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scoring'))
from aggregate import compare, leaderboard_key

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

def nav():
    return ' · '.join(f'[{i:02}](#case-{i:02})' for i in range(1,13))

CASEINTRO="""## Results by case

**Ranking.** The twelve case tables and the [overall table](#overall-results) rank planners by unrounded mean **Loss %**, lowest first. Bold highlights the lowest mean loss in the table. Exact ties use higher success, then shorter mean planning time, then the planner identifier. A dash indicates an unavailable value. Unscored entries follow scored entries. [Ranking and coverage](scoring/README.md#ranking-and-coverage) gives an example.

**Reading a row.** Solved and Success count accepted plans over all calls. Plan s averages elapsed planning time over every call, including failures. Execution s, the five [cost components](#cost-of-a-contact-free-execution), Mean cost and Loss % average scored trials only. Open contacts counts calls rejected for contact at submitted poses. Contact runs counts accepted calls with simulated contact. Stalled counts early stops, which can overlap contact runs.

**Case reference.** The reference above each table is the lowest-cost individual execution with no contact. A randomized planner can supply that run and still have a positive mean loss. The [workbook](results/CommonParking.xlsx?raw=true) includes individual trials below each case table.

The footprints and signed speeds use **HA&#42;+CG, trial 1** throughout. The path length follows the submitted rear-axle polyline. The blue profile is the timed reference and the dashed orange profile is the simulated response.
"""

SUMMARY="""## Overall results

**TOTAL_VALID of TOTAL_CALLS calls passed the open-loop checks.** Among those accepted plans, **TOTAL_CLEAR** ran without contact. STOP_SENTENCE [Starting states](results/initial_states.json) · [Submitted poses](results/input_checks.json) · [Gear changes and stops](results/direction_audit.json)

Read **[Loss %](scoring/README.md#ranking-and-coverage)** alongside **Success**, **Cases** and **Clear**. Each case contributes the mean over its contact-free executions. These case means receive equal weight. Each loss uses the reference for that case. A low loss based on a few tasks can rank ahead of a result covering all twelve.

| Column | Meaning |
|---|---|
| Solved · Success | Accepted plans over all calls and the corresponding percentage. The DET_COUNT deterministic planners have 12 calls each. The RAND_COUNT randomized planners have 360 each. |
| Cases | Number of tasks with at least one scored execution, out of 12. |
| Clear · Stalled | Contact-free executions over accepted plans, and the number stopped early by the watchdog. A stalled execution can be contact-free. |
| Plan s · Execution s | Mean planning wall time over every call, and mean simulated time to rest over cases with a score, both in seconds. |
| Mean cost · Loss % | Mean execution cost J and mean percentage loss relative to each case reference. Lower is better for both. The table is sorted by loss. |

**Survey** · ○ marks the SUBSET_COUNT implementations whose sources include a study in the survey's 167. × marks the EXTRA_COUNT with sources only in the wider collection of 805. Planner names link to the code.
"""

def render_tables(dataset, methods):
    """The renderer never reads a trial file. Its caller supplies audited rows."""
    counts={m['planner']:m['trials'] for m in methods}
    if not counts or len(counts)!=len(methods) or not set(counts.values())<={1,30}:
        raise ValueError('Invalid method registry')
    keys={(p,c,t) for p,n in counts.items() for c in range(1,13) for t in range(1,n+1)}
    if len(dataset)!=len(keys) or {(r['planner'],r['case_id'],r['trial']) for r in dataset}!=keys:
        raise ValueError(f'The tables require all {len(keys):,} distinct registered calls.')
    totals,refs=compare(dataset,verify=True)
    if set(refs) != set(range(1,13)):raise ValueError('Missing case minima')
    grouped=defaultdict(list)
    for r in dataset:grouped[r['case_id'],r['planner']].append(r)
    with (ROOT/'cases/CaseCatalog.csv').open(encoding='utf-8-sig',newline='') as h:
        names={int(r['id']):r['name'] for r in csv.DictReader(h)}
    total=f'{sum(bool(r["success"])for r in dataset):,}'
    admitted=[r for r in dataset if r['success']]
    if any(not isinstance(r.get('progress_stalled'),bool) for r in admitted):
        raise ValueError('Missing Boolean progress_stalled in admitted trials')
    stalled=sum(r['progress_stalled'] for r in admitted)
    pieces=[]
    total_clear=sum(not r['closed_hit_count'] for r in admitted)
    stop_note=(f'The watchdog stopped {stalled:,} executions early.' if stalled
               else 'Every admitted execution ran through its final stop.')
    deterministic=sum(n==1 for n in counts.values())
    subset=sum(bool(m['in_narrative']) for m in methods)
    overview=(SUMMARY.replace('TOTAL_CALLS',f'{len(dataset):,}')
              .replace('DET_COUNT',str(deterministic)).replace('RAND_COUNT',str(len(methods)-deterministic))
              .replace('SUBSET_COUNT',str(subset)).replace('EXTRA_COUNT',str(len(methods)-subset))
              .replace('TOTAL_VALID',total).replace('TOTAL_CLEAR',f'{total_clear:,}')
              .replace('STOP_SENTENCE',stop_note))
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
    pieces.extend([CASEINTRO,nav()])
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
            if len(attempts)!=m['trials']: raise ValueError('Missing calls for '+m['planner'])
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
        pieces.append(table(['Planner','Family','Loss %','Mean cost','Solved','Success','Plan s','Execution s','100T','Smooth','Open contacts','Contact runs','Stalled','Final XY','Final yaw','Track'],'ll'+'r'*14,ranked))
        pieces.append(f'[Case data](cases/Case{i:02}.mat) · [Plot data](figures/data/HA_CG_{i:02}_01.npz) · [Cost key](#cost-of-a-contact-free-execution) · [Overall results](#overall-results) · [All scenes](#parking-scenes)'+(f' · [Next case](#case-{i+1:02})' if i<12 else ''))
    pieces.append(overview)
    return '\n\n'.join(piece.strip() for piece in pieces)+'\n'
