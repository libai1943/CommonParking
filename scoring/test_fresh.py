"""Regression tests for native status, per-stage limits and the fresh batch ledger."""
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
from evaluate import digest, validate_native, replay, timing_evidence
from scipy.io import loadmat, savemat
from fresh_batch import ROOT, prepare, put, run


class FreshChecks(unittest.TestCase):
    def test_guidance_checks_coordinates_and_safety(self):
        import numpy as np
        from evaluate import check_guidance_samples
        raw=loadmat(ROOT/"cases"/"Case03.mat",simplify_cells=True)["caseData"]
        t=raw["task"]
        xyz=[t["xf"],t["yf"],t["thetaf"]]
        xy=np.array(xyz[:2])
        proof=dict(grid_size=[3,3,3], bounds=np.array([xy-1.,xy+1.]),
                   eligible_count=1,samples=xyz,sample_safe=[1],sample_values=np.array([0.]),
                   stages=dict(speed=-1))
        self.assertTrue(check_guidance_samples(3,proof,np.array([14]))["sample_geometry_checked"])
        with self.assertRaises(ValueError):
            check_guidance_samples(3,proof,np.array([15]))
        proof["sample_safe"]=[0]
        with self.assertRaises(ValueError):
            check_guidance_samples(3,proof,np.array([14]))

    def test_zero_shortcuts_is_distinct_from_absent(self):
        from evaluate import solver_evidence
        self.assertNotIn("shortening",solver_evidence(dict(solver={})))
        raw=dict(solver=dict(shortening=dict(attempts=0,accepted_shortcuts=0)))
        self.assertEqual(solver_evidence(raw)["shortening"]["attempts"],0)

    def test_exploration_and_choice_are_separate(self):
        from evaluate import solver_evidence
        raw=dict(planner="TEB",solver=dict(selected_origin="global_hybrid_astar"),
                 diagnostics=dict(cycles=[dict(exploration=dict(edges=37,sample_trials=19))]))
        q=solver_evidence(raw)
        self.assertEqual(q["exploration"][0]["sample_trials"],19)
        self.assertEqual(q["selected_origin"],"global_hybrid_astar")

    def test_inner_success_does_not_override_mesh_failure(self):
        from evaluate import solver_evidence
        raw,rec=self.sample(success=False)
        raw["diagnostics"]["mesh_check"]=dict(passed=0, max_bound_violation=.005)
        e=solver_evidence(raw)
        self.assertTrue(e["solver"]["success"])
        self.assertEqual(e["mesh"]["passed"],0)
        self.assertFalse(rec["success"])
        rec["success"]=True
        with self.assertRaisesRegex(ValueError,"failed native"):
            validate_native(rec,raw)

    def test_termination_and_public_log(self):
        from fresh_batch import describe_outcome
        for text, cause in (("Maximum_CpuTime_Exceeded","cpu_time_limit"),
                            ("CommonParking: wall-clock limit 99.466 s exceeded.","wall_time_limit"),
                            ("Maximum_Iterations_Exceeded","iteration_limit"),
                            ("IPOPT max_cpu_time: 28",None)):
            log = "output in C:/tmp/xyz; max_cpu_time: 95\n"+text
            row = dict(success=False,native_code="optimization_failed",failure_reason=log)
            describe_outcome(row, dict(success=False,code=row["native_code"],message=log))
            self.assertEqual(row["planner_status"].get("termination"),cause)
            self.assertNotIn("C:/tmp",str(row))
            self.assertEqual(len(row["planner_status"]["message_sha256"]),64)

    def test_polynomial_mesh_keeps_random_stream(self):
        import numpy as np
        from submission import submitted
        nodes=np.cos(np.linspace(-np.pi,0,120))
        data=dict(nodes=nodes,states_controls=np.c_[nodes,np.sin(nodes),np.exp(nodes)],tf=12.)
        raw=dict(planner="BOMP",diagnostics=dict(native=data,options=dict(constraintNodes=400)))
        previous=np.random.get_state()
        try:
            np.random.seed(123)
            a,_=submitted(raw)
            self.assertEqual(np.random.random(), np.random.RandomState(123).random_sample())
            np.random.seed(987)
            b,_=submitted(raw)
            np.testing.assert_array_equal(a,b)
        finally:
            np.random.set_state(previous)

    def test_mesh_does_not_consume_random_stream(self):
        import numpy as np
        from submission import submitted
        t=np.linspace(0.,12.,400)
        raw=dict(planner="CubicSDO",trajectory=dict(t=t,x=t,y=2*t,theta=0*t))
        previous=np.random.get_state()
        try:
            np.random.seed(123)
            a,_=submitted(raw)
            self.assertEqual(np.random.random(), np.random.RandomState(123).random_sample())
            np.random.seed(987)
            b,_=submitted(raw)
            np.testing.assert_array_equal(a,b)
        finally:
            np.random.set_state(previous)

    def sample(self, planner="CubicSDO", case=1, success=True):
        stage = dict(kind="hybrid_search", first_s=75., solver_s=80., total_s=155., stage_limit_s=100.,
                     evidence=dict(shared_initialization=False, success=True, search_wall_s=70.,
                                   certificate_wall_s=2., certificate=dict(swept_body_safe=True)))
        flag = dict(success=success, code="solved" if success else "ocp_or_mesh_check_failed", message="test")
        raw = dict(planner=planner, case_id=case, kind="trajectory", status=flag, trial_seed=261210101,
                   solver=dict(success=True, native_converged=True), diagnostics=dict(stages=stage),
                   solver_stage_s=80., seed_search_s=75., guidance_s=0., computation_time_s=155.)
        rec = dict(planner=planner, case_id=case, trial=1, seed=261210101, stage_kind=stage["kind"],
                   native_status=flag, success=success, solver_stage_s=80., seed_search_s=75.,
                   guidance_s=0., planning_s=155., failure_reason="" if success else "rejected")
        return raw, rec

    def test_wrapper_rejection_cannot_be_overridden(self):
        for planner in ("TriangleArea", "LIOM", "CubicSDO"):
            raw, rec = self.sample(planner, success=False)
            rec["success"] = True
            with self.assertRaisesRegex(ValueError, "failed native"):
                validate_native(rec, raw)

    def test_stage_provenance(self):
        raw,rec=self.sample()
        stage=raw["diagnostics"]["stages"]
        proof=stage["evidence"]
        self.assertEqual(timing_evidence(rec,raw)["first_stage_evidence"]["search_wall_s"],70.)
        proof["shared_initialization"]=True
        with self.assertRaisesRegex(ValueError,"independently"):
            timing_evidence(rec,raw)
        proof["shared_initialization"]=False
        proof["certificate_wall_s"]=6.
        with self.assertRaisesRegex(ValueError,"clock"):
            timing_evidence(rec,raw)

        rec["stage_kind"]="guidance"
        stage["evidence"]=dict(sample_seed=rec["seed"]+1)
        with self.assertRaisesRegex(ValueError,"sample seed"):
            timing_evidence(rec,raw)

    def test_uncertified_seed(self):
        raw, rec = self.sample()
        proof = raw["diagnostics"]["stages"]["evidence"]
        proof["certificate"]["swept_body_safe"] = False
        with self.assertRaisesRegex(ValueError, "swept-body certificate"):
            timing_evidence(rec, raw)

    def test_search_clock_matches_uniform_collision_mesh(self):
        import numpy as np
        from submission import submitted
        t = np.linspace(0., 8., 400)
        poses = np.column_stack((t, np.zeros((400, 2))))
        mesh = dict(t=t, poses=poses, phase_counts=[200, 201], phase_step_s=[8./399]*2)
        raw = dict(planner="HA_CG", diagnostics=dict(optimization_mesh=mesh))
        p, times = submitted(raw)
        np.testing.assert_array_equal(p, poses)
        np.testing.assert_array_equal(times, t)
        mesh["phase_counts"][0] -= 1
        with self.assertRaisesRegex(ValueError, "invalid native optimization mesh"):
            submitted(raw)

    def test_selected_solver_flag(self):
        raw, rec = self.sample()
        for d in (dict(exitflag=0), dict(success=False), dict(solve_result_num=401), dict(native_converged=False)):
            raw["diagnostics"]["selected_candidate_solver"] = d
            with self.assertRaises(ValueError):
                validate_native(rec, raw)

    def test_each_stage_separately(self):
        raw, rec = self.sample()
        validate_native(rec, raw)  # 75 + 80 > 100 is allowed.
        for name, key in (("seed_search_s", "first_s"), ("solver_stage_s", "solver_s"),
                          ("guidance_s", "first_s")):
            raw, rec = self.sample()
            if name == "guidance_s":
                rec["seed_search_s"] = raw["seed_search_s"] = 0.
                raw["diagnostics"]["stages"]["kind"] = rec["stage_kind"] = "guidance"
            rec[name] = raw[name] = raw["diagnostics"]["stages"][key] = 100.1
            rec["planning_s"] = raw["computation_time_s"] = raw["diagnostics"]["stages"]["total_s"] = (
                rec["seed_search_s"] + rec["solver_stage_s"] + rec["guidance_s"])
            with self.assertRaisesRegex(ValueError, "exceeded"):
                validate_native(rec, raw)

    def fixture(self, folder, success):
        native, receipts = folder/"native", folder/"receipts"
        native.mkdir(); (receipts/"references").mkdir(parents=True)
        tag = "CubicSDO_01_01"
        raw, rec = self.sample(success=success)
        meta = dict(planner=raw["planner"], case_id=1, trial=1, seed=raw["trial_seed"], stage_kind="hybrid_search",
                    budget_ms=100000, configuration_id="fixture-only", frozen_manifest_sha256="0"*64,
                    planner_source_sha256="1"*64, solver_stage_s=80., seed_search_s=75., guidance_s=0.,
                    planning_wall_s=155., planner_status=raw["status"], has_output=success)
        rec["source_file"] = "not-a-local-raw-path"
        rec["reference_file"] = ""
        if success:
            # A contact-free trajectory from case 1 exercises the receipt
            # pipeline. The fixture name is only an identity for this test.
            examples = ROOT/"results"/"examples"
            catalog = json.loads((ROOT/"results"/"trials400.json").read_bytes())
            clear = {f"{v['planner']}_{v['case_id']:02d}_{v['trial']:02d}.mat" for v in catalog
                     if v["case_id"]==1 and v["scored"] and v.get("kind")=="trajectory"
                     and v.get("open_pose_count")==400}
            options = [x for x in examples.glob("*_01_*.mat") if x.name in clear]
            self.assertTrue(options,"No admitted case 1 trajectory fixture")
            path = min(options,key=lambda x:(x.stem!=tag,x.name))
            example = loadmat(path, simplify_cells=True)
            ref = receipts/"references"/(tag+".mat")
            raw["trajectory"] = example["reference"]
            savemat(ref, dict(q=raw["trajectory"], caseData=example["caseData"]))
            rec.update(reference_file="not-a-local-reference-path", reference_sha256=digest(ref))
        savemat(native/(tag+".mat"), dict(result=raw))
        put(native/(tag+".json"), meta)
        rec["source_sha256"] = digest(native/(tag+".mat"))
        rec["metadata_sha256"] = digest(native/(tag+".json"))
        put(receipts/(tag+".json"), rec)
        return native, receipts, folder/"scores", tag

    def test_search_and_guidance_receipts(self):
        from fresh_batch import bind, campaign, read
        for stage in ("search", "hybrid_search", "guidance"):
            with tempfile.TemporaryDirectory() as temp:
                a, b, _, tag = self.fixture(Path(temp), False)
                raw, rec = a/(tag+".json"), b/(tag+".json")
                meta, item = read(raw), read(rec)
                meta["stage_kind"] = stage
                if stage == "guidance":
                    meta["seed_search_s"] = item["seed_search_s"] = 0.
                    meta["guidance_s"] = item["guidance_s"] = 75.
                put(raw, meta)
                item["metadata_sha256"] = digest(raw)
                put(rec, item)
                expected = tuple(meta[k] for k in ("planner","case_id","trial","seed"))
                bound, _, _ = bind(a,b,tag,expected,campaign(meta))
                self.assertEqual(bound["stage_kind"],stage)
                meta["stage_kind"] = "single"
                put(raw, meta)
                with self.assertRaisesRegex(ValueError, "Contradictory"):
                    bind(a,b,tag,expected,campaign(meta))

    def test_partial_rejection(self):
        with tempfile.TemporaryDirectory() as temp:
            a, b, out, tag = self.fixture(Path(temp), False)
            with self.assertRaisesRegex(ValueError, "Incomplete"):
                prepare(a, b, False)
            metrics = run(a, b, out, partial=True)
            self.assertEqual(metrics["outcomes"], {"rejected": 1})
            self.assertFalse((out/"trials400.json").exists())
            self.assertFalse((out/"assessed"/(tag+".mat")).exists())
            meta = a/(tag+".json")
            meta.write_bytes(meta.read_bytes()+b" ")
            with self.assertRaisesRegex(RuntimeError, "metadata_sha256"):
                run(a, b, out, partial=True)

    def test_retrack_resume_damage(self):
        with tempfile.TemporaryDirectory() as temp:
            a, b, out, tag = self.fixture(Path(temp), True)
            metrics = run(a, b, out, partial=True)
            self.assertEqual(metrics["outcomes"], {"scored": 1})
            ar = out/"assessed"/(tag+".mat")
            saved = json.loads(ar.with_suffix(".json").read_text(encoding="utf-8"))
            check = replay(ar)
            self.assertEqual(check["command_hash"], saved["command_hash"])
            self.assertAlmostEqual(check["total_cost"], saved["total_cost"], places=7)
            with patch("fresh_batch.score_record", side_effect=AssertionError("unnecessary retracking")):
                self.assertEqual(metrics, run(a, b, out, partial=True))
            ar.write_bytes(ar.read_bytes()+b" ")
            with self.assertRaisesRegex(RuntimeError, "checkpoint"):
                run(a, b, out, partial=True)


if __name__ == "__main__":
    unittest.main()
