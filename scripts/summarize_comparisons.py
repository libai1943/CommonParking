from pathlib import Path
import json,statistics
W=Path(__file__).resolve().parents[1]
summary=json.loads((W/'docs/trial_summary.json').read_text(encoding='utf-8'))
cases=json.loads((W/'docs/case_quality.json').read_text(encoding='utf-8'))
print('planner | calls | native | terminal | clear | joint | median duration | effort | gears')
for m in summary:
 q=m['quality'];print(m['planner'],m['calls'],m['native'],m['terminal'],m['collision_free'],m['joint'],*(q[k]['median'] for k in ['execution_time_s','smoothness_cost','gear_changes']),sep=' | ')
for a,b in [('Sinusoid_RTR','HJBA'),('HJBA','TEB'),('CC_PRM','LamirauxSmooth'),('HJBA','RRTStarConnect'),('DFTPAV_Path','H_OBCA')]:
 print('\nShared cases with at least half the calls passing:',a,b)
 pairs=[]
 for c in range(1,13):
  x=next(r for r in cases if r['planner']==a and r['case_id']==c);y=next(r for r in cases if r['planner']==b and r['case_id']==c)
  if x['joint']*2<x['calls'] or y['joint']*2<y['calls']:continue
  pairs.append((x,y));print(c,[(r['joint'],r['calls'],r['quality']['execution_time_s']['median'],r['quality']['smoothness_cost']['median']) for r in (x,y)])
 if pairs:
  print('Median across those case medians:',len(pairs),[(statistics.median(r[i]['quality']['execution_time_s']['median'] for r in pairs),statistics.median(r[i]['quality']['smoothness_cost']['median'] for r in pairs)) for i in [0,1]])
