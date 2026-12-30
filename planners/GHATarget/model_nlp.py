"""GHATarget model — CasADi transcription.

A0174. Fixed signs, conditional steering caps, moving trust regions and safe travel corridors.
"""
import casadi as ca
import numpy as np

from parking_nlp import Model, Table, span, grid, expand, reduce_rows, pairs


def build(data, initial):
    problem = Model(initial)

    N = float(data['N'])
    problem.check('N', N, integer=True, minimum=3)
    D = float(data['D'])
    problem.check('D', D, integer=True, minimum=2)
    lw = float(data['lw'])
    vmax = float(data['vmax'])
    amax = float(data['amax'])
    phimax = float(data['phimax'])
    wmax = float(data['wmax'])
    boundary = Table('boundary', data.get('boundary'))
    offset = Table('offset', data.get('offset'))
    box = Table('box', data.get('box'))
    max_time = float(data['max_time'])
    tf = problem.variable('tf', lo=.1, hi=max_time)
    _k0, = grid(span(1, N))
    x = problem.variable('x', (_k0,))
    y = problem.variable('y', (_k0,))
    theta = problem.variable('theta', (_k0,))
    v = problem.variable('v', (_k0,), lo=-vmax, hi=vmax)
    phi = problem.variable('phi', (_k0,), lo=-phimax, hi=phimax)
    a = problem.variable('a', (_k0,), lo=-amax, hi=amax)
    w = problem.variable('w', (_k0,), lo=-wmax, hi=wmax)
    i, j = grid(span(1, N), span(1, D))
    cx = problem.define('cx', (i, j), x[i]+offset[j,1]*ca.cos(theta[i])-offset[j,2]*ca.sin(theta[i]))
    cy = problem.define('cy', (i, j), y[i]+offset[j,1]*ca.sin(theta[i])+offset[j,2]*ca.cos(theta[i]))
    trust = Table('trust', data.get('trust'))
    drive = Table('drive', data.get('drive'))
    beta = float(data['beta'])
    gamma = float(data['gamma'])
    comfort = float(data['comfort'])

    i, = grid(span(1, N))
    _sum1 = ca.sum1((a[i]**2+v[i]**2*w[i]**2))
    _objective_time_effort = problem.define('time_effort', (), tf + comfort*_sum1)

    i, = grid(span(2, N-1))
    problem.bound('trust_x', 'x', (i,), lo=trust[i,1]-beta, hi=trust[i,1]+beta)
    problem.bound('trust_y', 'y', (i,), lo=trust[i,2]-beta, hi=trust[i,2]+beta)
    problem.constrain('fix_direction', drive[i]*v[i], lo=0, hi=np.inf)
    i, = grid(span(2, N-1))
    i = i[drive[i]<0]
    problem.bound('reverse_limit', 'phi', (i,), lo=-gamma*phimax, hi=gamma*phimax)
    i, = grid(span(1, N-1))
    problem.constrain('dx', (x[i+1]) - (x[i]+tf/(N-1)*v[i]*ca.cos(theta[i])))
    problem.constrain('dy', (y[i+1]) - (y[i]+tf/(N-1)*v[i]*ca.sin(theta[i])))
    problem.constrain('dtheta', (theta[i+1]) - (theta[i]+tf/(N-1)*v[i]*ca.tan(phi[i])/lw))
    problem.constrain('dv', (v[i+1]) - (v[i]+tf/(N-1)*a[i]))
    problem.constrain('dphi', (phi[i+1]) - (phi[i]+tf/(N-1)*w[i]))
    i, j = grid(span(1, N), span(1, D))
    problem.constrain('corridor_x', cx[i,j], lo=box[i,j,1], hi=box[i,j,2])
    problem.constrain('corridor_y', cy[i,j], lo=box[i,j,3], hi=box[i,j,4])
    problem.bound('start_x', 'x', (1,), lo=boundary[1], hi=boundary[1])
    problem.bound('start_y', 'y', (1,), lo=boundary[2], hi=boundary[2])
    problem.bound('start_theta', 'theta', (1,), lo=boundary[3], hi=boundary[3])
    problem.bound('finish_x', 'x', (N,), lo=boundary[4], hi=boundary[4])
    problem.bound('finish_y', 'y', (N,), lo=boundary[5], hi=boundary[5])
    problem.bound('finish_theta', 'theta', (N,), lo=boundary[6], hi=boundary[6])
    problem.bound('start_v', 'v', (1,), lo=0, hi=0)
    problem.bound('finish_v', 'v', (N,), lo=0, hi=0)
    problem.bound('start_phi', 'phi', (1,), lo=0, hi=0)
    problem.bound('start_a', 'a', (1,), lo=0, hi=0)
    problem.bound('finish_a', 'a', (N,), lo=0, hi=0)
    problem.bound('start_w', 'w', (1,), lo=0, hi=0)
    problem.bound('finish_w', 'w', (N,), lo=0, hi=0)

    return problem.finish(_objective_time_effort)
