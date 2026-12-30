"""Solver-free unit tests of model equations, initialization and vehicle bounds.

Run with the same Python environment as the benchmark:
    python -B tests/test_casadi_models.py
"""
from pathlib import Path
import runpy
import sys
import unittest

import casadi as ca
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "common" / "casadi"))
from parking_nlp import Table


def model(planner, data, initial, name="model"):
    code = ROOT / "planners" / planner / (name + "_nlp.py")
    return runpy.run_path(str(code))["build"](data, initial)


def evaluate(problem):
    nlp = problem.nlp
    fun = ca.Function("evaluate", [nlp["x"]], [nlp["f"], nlp["g"]])
    val, g = fun(problem.args["x0"])
    return float(val), g.full().ravel()


def vector(*values):
    return {(i,): v for i, v in enumerate(values, 1)}


def corridor():
    # Four one-second steps under explicit Euler: rest, rest, 1 m/s, rest, rest.
    data = dict(N=5, D=2, lw=2.8, vmax=2.5, amax=1., phimax=.7, wmax=.5,
                max_time=20., boundary=vector(0, 0, 0, 1, 0, 0),
                offset={(1, 1): .75, (1, 2): -.25, (2, 1): .25, (2, 2): .25},
                box={(i, k, j): (-2 if j % 2 else 2)
                     for i in range(1, 6) for k in (1, 2) for j in range(1, 5)})
    initial = dict(tf=4., x=vector(0, 0, 0, 1, 1),
                   v=vector(0, 0, 1, 0, 0), a=vector(0, 1, -1, 0, 0))
    return data, initial


class ModelTests(unittest.TestCase):
    def test_fractional_coefficients_and_defaults(self):
        table = Table("previous_phi", {(1,): .25, (3,): -.15}, 0)
        np.testing.assert_allclose(table[[1, 2, 3, 4]], [.25, 0., -.15, 0.])
        with self.assertRaises(ValueError):
            Table("required", {(2,): .25})[1]

    def test_stc_dynamics_and_disc_offsets(self):
        data, initial = corridor()
        m = model("STC", data, initial)
        obj, g = evaluate(m)
        self.assertEqual(obj, 4)
        np.testing.assert_allclose(g[:20], 0)
        np.testing.assert_allclose(g[20:30:2], [.75, .75, .75, 1.75, 1.75])
        np.testing.assert_allclose(g[21:30:2], [.25, .25, .25, 1.25, 1.25])
        np.testing.assert_allclose(g[30:], [-.25, .25] * 5)
        np.testing.assert_allclose(m.args["lbg"][20:], -2)
        np.testing.assert_allclose(m.args["ubg"][20:], 2)

    def test_liom_dynamics_and_disc_offsets(self):
        data, initial = corridor()
        data.update(weight_penalty=1e4, weight_energy=.2, AX=[], AY=[])
        m = model("LIOM", data, initial)
        values = m.values(m.args["x0"])
        self.assertAlmostEqual(values["dynamic_penalty"], 0.)
        self.assertAlmostEqual(values["geometry_penalty"], 0.)
        self.assertAlmostEqual(values["infeasibility"], 0.)
        for k, x in enumerate([0, 0, 0, 1, 1], 1):
            self.assertAlmostEqual(values["cx"][k, 1], x+.75)
            self.assertAlmostEqual(values["cx"][k, 2], x+.25)
            self.assertAlmostEqual(values["cy"][k, 1], -.25)
            self.assertAlmostEqual(values["cy"][k, 2], .25)
        self.assertAlmostEqual(evaluate(m)[0], 4.4/1e4)

    def test_liom_boundary_speeds_and_free_terminal_steering(self):
        data, initial = corridor()
        data.update(weight_penalty=1e4, weight_energy=.2, AX=[], AY=[])
        m = model("LIOM", data, initial)
        for key in ("lbx", "ubx"):
            values = m.values(m.args[key])
            self.assertEqual(values["v"][1,], 0.)
            self.assertEqual(values["v"][5,], 0.)
            self.assertEqual(values["phi"][1,], 0.)
            self.assertEqual(values["phi"][5,], -.7 if key == "lbx" else .7)

    def test_liom_sparse_auxiliaries_and_scaled_penalty(self):
        data, initial = corridor()
        data.update(weight_penalty=1e4, weight_energy=.2, AX=[(3, 1)], AY=[])
        initial.update(ux={(3, 1): 1.})
        m = model("LIOM", data, initial)
        values = m.values(m.args["x0"])
        self.assertEqual(values["cx"][3, 1], 1.)
        self.assertEqual(values["cx"][5, 1], 1.75)
        self.assertEqual(values["cy"][5, 1], -.25)
        self.assertAlmostEqual(values["infeasibility"], .25**2)
        self.assertAlmostEqual(values["nominal_cost"], 4.4)
        self.assertAlmostEqual(evaluate(m)[0], .25**2 + 4.4 / 1e4)

    def test_corridor_domains(self):
        data, initial = corridor()
        with self.assertRaises(ValueError):
            model("LIOM", dict(data, D=1), initial)
        with self.assertRaises(ValueError):
            model("STC", dict(data, D=1), initial)
        data.update(weight_penalty=1e4, weight_energy=.2, AX=[(1, 1)], AY=[])
        with self.assertRaises(ValueError):
            model("LIOM", data, initial)

    def test_dual_clearance_sign_and_obstacle_edges(self):
        # A 2 m square centered at x=4, rear axle at x=0. The body extends
        # 1 m forward and the separating plane is x=3.
        data = dict(N=3, M=1, E=4, first=vector(1), last=vector(4),
                    b=vector(-3, 5, 1, 1), g=vector(1, 1, 1, 1),
                    pose={(i, k): 0 for i in range(1, 4) for k in range(1, 4)},
                    A={(i, j): val for i, row in enumerate([(-1, 0), (1, 0), (0, 1), (0, -1)], 1)
                       for j, val in enumerate(row, 1)})
        initial = {"lambda": {(i, 1): 1 for i in range(1, 4)},
                   "mu": {(i, 1, 1): 1 for i in range(1, 4)}}
        m = model("H_OBCA", data, initial, name="dual")
        obj, g = evaluate(m)
        self.assertEqual(obj, -6)
        self.assertEqual(m.values(m.args["x0"])["clearance"], 6)
        np.testing.assert_allclose(g, [0, 0, 0, 0, 0, 0, 1, 1, 1])

    def test_hyperplane_interval_envelope(self):
        data = dict(N=1, radius=3., lw=2.5, support_tol=.01)
        initial = dict(h=.2, theta={(0,): .1, (1,): .15}, v={(0,): -.4, (1,): -.5},
                       phi={(0,): 0., (1,): 0.}, a={(0,): -.5}, omega={(0,): 0.})
        seed = runpy.run_path(str(ROOT / "planners" / "HyperplaneOCP" / "stages.py"))["seed"]
        seeded = seed(data, initial)
        self.assertAlmostEqual(seeded["sv"][0,], .5)
        self.assertAlmostEqual(seeded["reserve"][0,], .01 + .2**2 * .5 / 8.)


    def test_bomp_pose_and_explicit_initialization(self):
        data = dict(N=3, boundary=vector(3., 4., .2))
        seed = runpy.run_path(str(ROOT / "planners" / "BOMP" / "stages.py"))["seed"]
        seeded = seed(data, {"x": {(2,): 5.}})
        self.assertEqual(seeded["x"], vector(3., 5., 3.))
        self.assertEqual(seeded["y"], vector(4., 4., 4.))
        self.assertEqual(seeded["theta"], vector(.2, .2, .2))

    def test_dual_failure_cannot_launch_joint_nlp(self):
        run = runpy.run_path(str(ROOT / "planners" / "H_OBCA" / "stages.py"))["run"]

        def fail(data, initial):
            return {}, {"success": False}

        _, info = run({}, {}, {}, {}, fail, lambda *_: self.fail("dual failed"))
        self.assertFalse(info["success"])

    def test_dual_values_pass_to_joint_nlp(self):
        run = runpy.run_path(str(ROOT / "planners" / "H_OBCA" / "stages.py"))["run"]
        dual = {"lambda": {(1, 1): .85}, "mu": {(1, 1, 1): .75}}

        def solve(data, initial):
            self.assertEqual(initial, dict(dual, tf=8.))
            return {"tf": 6.}, {"success": True}

        values, info = run({}, {}, {}, {"tf": 8.}, lambda *_: (dual, {"success": True}), solve)
        self.assertEqual(values["tf"], 6.)
        self.assertTrue(info["dual_initialization"]["success"])


if __name__ == "__main__":
    unittest.main()
