"""CasADi SX transcription support. Indices preserve the planner's original labels.

Each model creates scalar or indexed decisions and named expressions, then
returns the problem and the vectors needed by nlpsol. This module never
selects a solver or replaces an unsuccessful candidate.
"""
from collections.abc import Mapping

import casadi as ca
import numpy as np


def as_int(x):
    a = np.asarray(x)
    v = a.astype(np.int64, copy=False)
    if a.dtype.kind not in "iu" and not np.array_equal(a, v):
        raise ValueError("Nonintegral array index")
    return v


def span(first, last, step=1):
    """An inclusive interval of integer labels."""
    return np.arange(int(as_int(first)), int(as_int(last)) + 1, step, dtype=np.int64)


def grid(*arrays):
    if len(arrays) == 1:
        return (np.asarray(arrays[0]),)
    return tuple(a.ravel() for a in np.meshgrid(*arrays, indexing="ij"))


def expand(axes, first, last):
    """Extend a domain by one index whose bounds depend on earlier indices."""
    n = len(axes[0])
    lo, hi = (np.broadcast_to(as_int(v), (n,)) for v in (first, last))
    width = np.maximum(0, hi - lo + 1)
    rows = np.repeat(np.arange(n), width)
    labels = np.arange(len(rows)) + (lo - np.cumsum(width) + width)[rows]
    return rows, labels


def pairs(labels, nodes, discs):
    if not len(labels):
        return np.empty(0, dtype=int), np.empty(0, dtype=int)
    a = as_int(sorted(labels))
    if a.ndim != 2 or a.shape[1] != 2 or len(set(map(tuple, a))) != len(a):
        raise ValueError("Invalid set of index pairs")
    if np.any(a < [2, 1]) or np.any(a > [nodes, discs]):
        raise ValueError("Auxiliary index outside the corridor domain")
    return a[:, 0], a[:, 1]


def reduce_rows(rows, count, expr):
    """Sum the entries of an SX or numeric vector separately for each row."""
    if not isinstance(expr, (ca.SX, ca.DM)):
        return np.bincount(rows, weights=expr, minlength=count)
    if len(rows) == 0:
        return ca.SX.zeros(count, 1)
    layout = ca.Sparsity.triplet(count, len(rows), rows.tolist(), list(range(len(rows))))
    return ca.mtimes(ca.DM.ones(layout), expr)


class Table:
    """Numeric coefficient tensor indexed by the labels in the model."""
    def __init__(self, name, values, default=None):
        self.name, self.default = name, default
        self.array = None
        if values is None or len(values) == 0:
            return
        if not isinstance(values, Mapping):
            raise TypeError(f"{name}: table data must have tuple keys")
        ix = as_int(list(values))
        if ix.ndim == 1:
            ix = ix[:, None]
        if ix.min() < 0:
            raise IndexError(f"{name}: invalid input labels")
        self.array = np.full(tuple(ix.max(axis=0) + 1),
                             np.nan if default is None else default, dtype=np.float64)
        self.array[tuple(ix.T)] = np.fromiter(values.values(), dtype=np.float64, count=len(values))

    def __getitem__(self, key):
        ix = tuple(as_int(a) for a in (key if isinstance(key, tuple) else (key,)))
        if not np.broadcast_shapes(*(a.shape for a in ix)) == () and any(a.size == 0 for a in ix):
            return np.empty(0)
        if self.array is None:
            if self.default is None:
                raise KeyError(f"Missing input table {self.name}")
            return np.full(np.broadcast_shapes(*(a.shape for a in ix)), self.default, dtype=np.float64)
        if len(ix) != self.array.ndim or any(np.any(a < 0) for a in ix):
            raise IndexError(f"{self.name}: index out of domain")
        if self.default is not None and any(np.any(a >= size) for a, size in zip(ix, self.array.shape)):
            inside = np.logical_and.reduce(np.broadcast_arrays(*(a < n for a, n in zip(ix, self.array.shape))))
            clipped = tuple(np.minimum(a, n - 1) for a, n in zip(ix, self.array.shape))
            value = np.where(inside, self.array[clipped], self.default)
        else:
            value = self.array[ix]
        if not np.all(np.isfinite(value)):
            raise ValueError(f"{self.name}: missing or non-finite coefficient")
        return value


class Field:
    """Vector of decision variables or expressions with aligned index axes."""
    def __init__(self, name, axes, value):
        self.axes, self.name, self.value = axes, name, value
        if not axes:
            self.ids = None
            return
        n = len(axes[0])
        self.ids = np.full(tuple(int(a.max()) + 1 if n else 0 for a in axes), -1, dtype=np.int64)
        self.ids[axes] = np.arange(n)
        if value.numel() != n:
            raise ValueError(f"{name}: expression shape does not match index domain")

    def locate(self, key):
        ix = tuple(as_int(a) for a in (key if isinstance(key, tuple) else (key,)))
        if len(ix) != len(self.axes) or any(np.any(a < 0) for a in ix):
            raise IndexError(f"{self.name}: index out of domain")
        if any(a.size == 0 for a in ix):
            return np.empty(np.broadcast_shapes(*(a.shape for a in ix)), dtype=np.int64)
        ids = self.ids[ix]
        if np.any(ids < 0):
            raise IndexError(f"{self.name}: missing index")
        return ids

    def __getitem__(self, key):
        ids = self.locate(key)
        if np.ndim(ids) == 0:
            return self.value[int(ids)]
        if not ids.size:
            return ca.SX.zeros(0, 1)
        return self.value[ids.tolist()]

    def fill(self, axes, fallback):
        """Use auxiliary decisions only on the explicitly active index pairs."""
        value = ca.SX(fallback)
        if self.value.numel():
            offsets = np.ravel_multi_index(tuple(a - full.min() for a, full in zip(self.axes, axes)),
                                           tuple(int(a.max() - a.min() + 1) for a in axes))
            value[offsets.tolist()] = self.value
        return value


def _flat(value, n):
    if isinstance(value, ca.DM):
        value = value.full().ravel()
    return np.broadcast_to(np.asarray(value, dtype=float), (n,)).copy()


class Model:
    """A numerical transcription with named fields for solution export."""
    def __init__(self, initial):
        self.initial = initial
        self.fields, self.decisions, self.rows = {}, {}, {}
        self._x, self._g = [], []
        self._x0, self._lb, self._ub, self._gl, self._gu = [], [], [], [], []
        self._outputs = None

    @staticmethod
    def check(name, value, integer=False, minimum=None, positive=False):
        """Check the parameter domain before constructing any SX expressions."""
        if isinstance(value, Mapping):
            value = np.fromiter(value.values(), dtype=float, count=len(value))
        if not np.all(np.isfinite(value)):
            raise ValueError(f"{name}: non-finite parameter")
        if integer and not np.all(value == np.rint(value)):
            raise ValueError(f"{name}: expected integer labels")
        if minimum is not None and np.any(value < minimum):
            raise ValueError(f"{name}: expected a value >= {minimum}")
        if positive and np.any(value <= 0):
            raise ValueError(f"{name}: expected a positive value")

    def define(self, name, axes, expression):
        sym = ca.SX(expression)
        field = Field(name, axes, sym)
        self.fields[name] = field
        return field if axes else sym

    def variable(self, name, axes=(), lo=-np.inf, hi=np.inf):
        n = len(axes[0]) if axes else 1
        sym = ca.SX.sym(name, n, 1)
        val = self.initial.get(name, {} if axes else 0.0)
        if axes:
            if not isinstance(val, Mapping):
                raise TypeError(f"{name}: expected indexed initial values")
            vector = np.zeros(n)
            if val:
                ix = as_int(list(val))
                if ix.ndim == 1:
                    ix = ix[:, None]
                ids = Field(name, axes, sym).locate(tuple(ix.T))
                vector[ids] = np.fromiter(val.values(), dtype=float, count=len(val))
        else:
            vector = np.array([val], dtype=float)
        if not np.all(np.isfinite(vector)):
            raise ValueError(f"{name}: non-finite initial value")
        self.decisions[name] = len(self._x)
        self._x.append(sym)
        self._x0.append(vector)
        self._lb.append(_flat(lo, n))
        self._ub.append(_flat(hi, n))
        return self.define(name, axes, sym)

    def bound(self, label, name, key, lo=-np.inf, hi=np.inf):
        """Place simple box constraints directly on the decision vector."""
        pos = self.decisions[name]
        ids = self.fields[name].locate(key) if key else 0
        np.maximum.at(self._lb[pos], ids, lo)
        np.minimum.at(self._ub[pos], ids, hi)
        self.rows[label] = ("bound", name)

    def constrain(self, label, expr, lo=0, hi=0):
        value = ca.SX(expr)
        n = value.numel()
        if n == 0:
            return
        self.rows[label] = ("constraint", n)
        self._g.append(value)
        self._gl.append(_flat(lo, n))
        self._gu.append(_flat(hi, n))

    def finish(self, objective):
        self.nlp = {"x": ca.vertcat(*self._x), "f": objective, "g": ca.vertcat(*self._g)}
        self.args = dict(x0=np.concatenate(self._x0), lbx=np.concatenate(self._lb),
                         ubx=np.concatenate(self._ub), lbg=np.concatenate(self._gl) if self._gl else np.empty(0),
                         ubg=np.concatenate(self._gu) if self._gu else np.empty(0))
        if np.any(self.args["lbx"] > self.args["ubx"]) or np.any(self.args["lbg"] > self.args["ubg"]):
            raise ValueError("Inconsistent model bounds")
        return self

    def values(self, decision):
        if self._outputs is None:
            self._outputs = ca.Function("read_solution", [self.nlp["x"]],
                                        [ca.vertcat(*(f.value for f in self.fields.values()))])
        values = self._outputs(decision).full().ravel()
        result = {}
        start = 0
        for name, field in self.fields.items():
            n = field.value.numel()
            if field.axes:
                result[name] = dict(zip(zip(*(a.tolist() for a in field.axes)), values[start:start+n].tolist()))
            else:
                result[name] = float(values[start])
            start += n
        return result
