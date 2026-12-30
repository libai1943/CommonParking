"""Create the 13 worksheet data blocks directly from verified rows."""
from collections import defaultdict
from statistics import fmean
import csv
from render_tables import ROOT, display, mark, FAMILIES, leaderboard_key


def sheet_data(records, methods, totals, best):
    with (ROOT/'cases/CaseCatalog.csv').open(encoding='utf-8-sig',newline='') as f:
        titles = {int(row['id']): row['name'] for row in csv.DictReader(f)}
    grouped = defaultdict(list)
    by_name = {m['planner']:m for m in methods}
    for r in records:
        grouped[r['case_id'],r['planner']].append(r)
    def name(p):
        return display(p).replace('&#42;','*')
    def avg(rows,k):
        return fmean(r[k] for r in rows) if rows else None
    def pct(v):
        return v/100 if v is not None else None
    def count_stops(rows):
        return sum(r['progress_stalled'] for r in rows) if rows else None
    summary = []
    for q in totals:
        p = q['planner']
        m = by_name[p]
        valid = [r for i in range(1,13) for r in grouped[i,p] if r['success']]
        summary.append([name(p),FAMILIES[m['category']],mark(m),pct(q['mean_loss_percent']),q['mean_cost'],
            q['valid'],q['attempts'],q['success_fraction'],q['cases_with_loss'],q['scored'] if valid else None,
            count_stops(valid),q['mean_planning_s'],q['mean_execution_s'],m['description'],m['citation'],m.get('doi') or None])
    cases = []
    run_fields = ('execution_s','tf_cost','smoothness_cost')
    terminal = ('terminal_position_penalty','terminal_heading_penalty','tracking_penalty')
    for i in range(1,13):
        means, detail, rank = [], [], {}
        for m in methods:
            p = m['planner']
            calls = sorted(grouped[i,p],key=lambda r:r['trial'])
            if [r['trial'] for r in calls]!=list(range(1,m['trials']+1)):
                raise ValueError(f'Case {i}, {p}: incomplete trial list')
            valid = [r for r in calls if r['success']]
            scored = [r for r in calls if r['scored']]
            prefix = [name(p),FAMILIES[m['category']]]
            loss = avg(scored,'loss_percent')
            success = len(valid)/len(calls)
            planning = avg(calls,'planning_s')
            rank[name(p)] = leaderboard_key(p,loss,success,planning)
            means.append(prefix+[pct(loss),avg(scored,'total_cost'),len(valid),len(calls),success,planning,
                *[avg(scored,k) for k in run_fields],sum(r.get('open_hit_count',0)>0 for r in calls),
                len(valid)-len(scored) if valid else None,count_stops(valid),*[avg(scored,k) for k in terminal]])
            for r in calls:
                ok = r['success']
                detail.append(prefix+[r['trial'],int(ok),r.get('closed_hit_count') if ok else None,
                    r['planning_s'],*[r.get(k) for k in run_fields],int(r.get('open_hit_count',0)>0),
                    int(r['closed_hit_count']>0) if ok else None,int(r['progress_stalled']) if ok else None,
                    int(r['scored']),*[r.get(k) for k in (*terminal,'total_cost')],pct(r.get('loss_percent'))])
        means.sort(key=lambda row:rank[row[0]])
        detail.sort(key=lambda row:(rank[row[0]],row[2]))
        if len(means)!=len(by_name) or len(detail)!=sum(m['trials'] for m in methods):
            raise ValueError('Worksheet size mismatch')
        ref = best[i]
        # Excel MATCH returns the first exact minimum in ranked order, including ties.
        winner = min((row for row in detail if row[12]),key=lambda row:row[16])
        if winner[16]!=ref['cost']:
            raise ValueError('Worksheet and ledger differ on the lowest scored cost')
        cases.append(dict(title=titles[i],tab=f'Case{i:02}',best=[winner[16],winner[0],winner[2]],
                          means=means,detail=detail))
    return dict(test=False,summary=summary,cases=cases)
