"""Small in-memory regression tests. No campaign files are read or written."""
import unittest
from collections import Counter
from copy import deepcopy
from io import BytesIO
from importlib.util import find_spec
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED
import sys

sys.path.insert(0,str(Path(__file__).resolve().parent))
from audit_fresh import check_scores, check_registry, ROOT
from fresh_batch import registry, read, key
from release_fresh import geometry
from contrast_trials import differences
from render_tables import render_tables
from workbook_data import sheet_data
from aggregate import compare, loss_percent
from evaluate import replay
from scipy.io import loadmat
import numpy as np


def calls():
    out = []
    for p,c,t,seed in registry().values():
        success = (c%2==1 and t != 3)
        scored = success and t!=2
        r = dict(planner=p,case_id=c,trial=t,seed=seed,success=success,scored=scored,
                 planning_s=float(t),native_code='test',native_success=success,open_hit_count=0,
                 solver_stage_s=float(t),seed_search_s=0.,guidance_s=0.,stage_kind='single')
        if success:
            r.update(closed_hit_count=int(not scored),progress_stalled=False)
        if scored:
            r.update(execution_s=float(t),tf_cost=100*t,smoothness_cost=0.,terminal_position_penalty=0.,
                     terminal_heading_penalty=0.,tracking_penalty=0.,total_cost=100*t)
        out.append(r)
    # Complete the even case denominators with a single admitted method.
    for r in out:
        if r['planner']=='HA_CG' and r['case_id']%2==0:
            r.update(success=True,native_success=True,scored=True,closed_hit_count=0,progress_stalled=False,
                     execution_s=2.,tf_cost=200.,smoothness_cost=0.,terminal_position_penalty=0.,
                     terminal_heading_penalty=0.,tracking_penalty=0.,total_cost=200.)
    _,best = compare(out)
    for r in out:
        if r['scored']:
            r['loss_percent']=loss_percent(r,best[r['case_id']]['cost'])
    return out


class ReleaseTests(unittest.TestCase):
    @unittest.skipUnless(find_spec('xlsxwriter'), 'Optional XLSX writer unavailable')
    def test_public_workbook(self):
        from render_workbook import render, trial_start
        from workbook import verify
        rows = calls()
        totals,best = compare(rows,verify=True)
        data = sheet_data(rows,read(ROOT/'results/methods.json'),totals,best)
        book, changed = BytesIO(), BytesIO()
        render(book,data)
        verify(book,data)
        # A stale cache alone cannot validate a changed cell formula.
        with ZipFile(book) as src, ZipFile(changed,'w',compression=ZIP_DEFLATED) as dst:
            for name in src.namelist():
                body=src.read(name)
                if name=='xl/worksheets/sheet2.xml':
                    scene=data['cases'][0]
                    first=trial_start(scene)
                    ref=f'MIN(R{first}:R{first+len(scene["detail"])-1})'.encode()
                    self.assertIn(ref,body)
                    body=body.replace(ref,ref.replace(b'MIN',b'MAX'),1)
                dst.writestr(name,body)
        with self.assertRaisesRegex(ValueError,'formula region'):
            verify(changed,data)

    def test_table_shape_ranking_and_denominators(self):
        methods = read(ROOT/'results/methods.json')
        counts = check_registry(methods)
        rows = calls()
        totals,best = compare(rows,verify=True)
        tables = render_tables(rows,methods)
        self.assertEqual(len(rows),12*sum(counts.values()))
        self.assertEqual(tables.count('|Planner|Family|'),13)
        self.assertEqual(tables.count('### Case '),12)
        self.assertNotIn('**Two examples.**',tables)
        book = sheet_data(rows,methods,totals,best)
        self.assertEqual(len(book['summary']),len(counts))
        self.assertEqual(len(book['cases']),12)
        for c in book['cases']:
            self.assertEqual(len(c['means']),len(counts))
            self.assertEqual(len(c['detail']),sum(counts.values()))
            self.assertTrue(all(q[16] is None and q[17] is None for q in c['detail'] if not q[12]))
        if 30 in counts.values():
            q = next(q for q in totals if counts[q['planner']]==30)
            self.assertEqual((q['valid'],q['attempts'],q['scored'],q['cases_with_loss']),(174,360,168,6))
            self.assertEqual(q['mean_planning_s'],15.5)
            expected = 100*(sum(range(1,31))-5)/28
            self.assertAlmostEqual(q['mean_cost'],expected)
            self.assertAlmostEqual(q['mean_loss_percent'],expected-100)
        with self.assertRaisesRegex(ValueError,'distinct registered calls'):
            render_tables(rows[:-1],methods)
        with self.assertRaisesRegex(ValueError,'distinct registered calls'):
            render_tables(rows[:-1]+[rows[0]],methods)

    def test_rejection_and_independent_stage_caps(self):
        r=dict(planner='X',case_id=1,trial=1,seed=261210101,success=False,native_success=False,
               scored=False,budget_ms=100000,native_code='planning_deadline_exceeded',failure_reason='late',
               planner_status=dict(success=False,code='planning_deadline_exceeded'),stage_kind='search',
               seed_search_s=100.1,guidance_s=0.,solver_stage_s=0.,planning_s=100.1,disposition='rejected')
        check_scores(r)
        with self.assertRaisesRegex(ValueError,'stage cap'):
            check_scores(dict(r,native_success=True,planner_status=dict(success=True,code=r['native_code'])))
        with self.assertRaisesRegex(ValueError,'Timing stage mismatch'):
            check_scores(dict(r,stage_kind='single'))
        with self.assertRaisesRegex(ValueError,'unscored'):
            check_scores(dict(r,total_cost=0))

    def test_differences_by_id(self):
        jobs = dict(list(registry().items())[:3])
        rows = [dict(planner=p,case_id=i,trial=t,seed=s,planning_s=3.,solver_stage_s=3.,
                     seed_search_s=0.,guidance_s=0.,success=False,scored=False,native_code='unknown')
                for p,i,t,s in jobs.values()]
        a = list(reversed(deepcopy(rows)))
        a[0].update(solver_stage_s=100.2,planning_s=100.2)
        report = differences(rows,a,jobs)
        self.assertEqual(len(report['timeouts']),1)
        self.assertEqual(report['summary']['pairs'],3)
        self.assertFalse(report['misalignment'])
        a[1]['seed']+=1
        report=differences(rows,[a[1],a[2],a[2]],jobs)
        self.assertEqual(Counter(q['issue'] for q in report['misalignment']),
                         dict(duplicate=1,missing=1,wrong_seed=1))

    def test_read_only_graph_fixture(self):
        tag=key('HA_CG',1,1)
        path=ROOT/'results'/'examples'/(tag+'.mat')
        fixture=ROOT/'figures'/'data'/(tag+'.npz')
        if not path.is_file() or not fixture.is_file():
            self.skipTest('No paired example and plot fixture')
        data=loadmat(path,simplify_cells=True)
        row=replay(path)
        memory=BytesIO()
        with np.load(fixture) as expected:
            geometry(memory,data,expected['path'],row)
            memory.seek(0)
            with np.load(memory) as actual:
                self.assertEqual(set(actual),{'mesh','mesh_t','profiles','path','reference'})
                for k in actual:
                    np.testing.assert_allclose(actual[k],expected[k],atol=1e-8,rtol=0.)


if __name__ == '__main__':
    unittest.main()
