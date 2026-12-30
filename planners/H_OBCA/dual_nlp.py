"""H_OBCA dual — CasADi transcription.

Convex distance-dual warm start, as in authors' DualMultWS.jl.
"""
import casadi as ca
import numpy as np

from parking_nlp import Model, Table, span, grid, expand, reduce_rows, pairs


def build(data, initial):
    problem = Model(initial)

    N = float(data['N'])
    problem.check('N', N, integer=True, minimum=3)
    M = float(data['M'])
    problem.check('M', M, integer=True, minimum=1)
    E = float(data['E'])
    problem.check('E', E, integer=True, minimum=3)
    first = Table('first', data.get('first'))
    problem.check('first', data.get('first', {}), integer=True)
    last = Table('last', data.get('last'))
    problem.check('last', data.get('last', {}), integer=True)
    A = Table('A', data.get('A'))
    b = Table('b', data.get('b'))
    g = Table('g', data.get('g'))
    pose = Table('pose', data.get('pose'))
    _k0, _k1 = grid(span(1, N), span(1, E))
    lam = problem.variable('lambda', (_k0, _k1), lo=0)
    _k0, _k1, _k2 = grid(span(1, N), span(1, M), span(1, 4))
    mu = problem.variable('mu', (_k0, _k1, _k2), lo=0)

    i, j = grid(span(1, N), span(1, M))
    _row, k = expand((i, j), 1, 4)
    _sum2 = reduce_rows(_row, len(i), g[k]*mu[i[_row],j[_row],k])
    _row, k = expand((i, j), first[j], last[j])
    _sum3 = reduce_rows(_row, len(i), (A[k,1]*pose[i[_row],1]+A[k,2]*pose[i[_row],2]-b[k])*lam[i[_row],k])
    _sum1 = ca.sum1(( -_sum2+_sum3))
    _objective_clearance = problem.define('clearance', (), _sum1)

    i, j = grid(span(1, N), span(1, M))
    _row, k = expand((i, j), first[j], last[j])
    _sum4 = reduce_rows(_row, len(i), A[k,1]*lam[i[_row],k])
    _row, k = expand((i, j), first[j], last[j])
    _sum5 = reduce_rows(_row, len(i), A[k,2]*lam[i[_row],k])
    problem.constrain('dual_x', mu[i,j,1]-mu[i,j,2]+ca.cos(pose[i,3])*_sum4+ca.sin(pose[i,3])*_sum5, lo=0, hi=0)
    _row, k = expand((i, j), first[j], last[j])
    _sum6 = reduce_rows(_row, len(i), A[k,1]*lam[i[_row],k])
    _row, k = expand((i, j), first[j], last[j])
    _sum7 = reduce_rows(_row, len(i), A[k,2]*lam[i[_row],k])
    problem.constrain('dual_y', mu[i,j,3]-mu[i,j,4]-ca.sin(pose[i,3])*_sum6+ca.cos(pose[i,3])*_sum7, lo=0, hi=0)
    _row, k = expand((i, j), first[j], last[j])
    _sum8 = reduce_rows(_row, len(i), A[k,1]*lam[i[_row],k])
    _row, k = expand((i, j), first[j], last[j])
    _sum9 = reduce_rows(_row, len(i), A[k,2]*lam[i[_row],k])
    problem.constrain('normal_bound', (_sum8)**2+(_sum9)**2, lo=-np.inf, hi=1)

    return problem.finish(-_objective_clearance)
