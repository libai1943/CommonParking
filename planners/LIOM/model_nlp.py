"""LIOM model — CasADi transcription.

Li et al. TITS 2022, Eq. (10), (17)-(22), Algorithm 3.
First-order explicit Runge-Kutta; nonlinear equalities are PENALTIES.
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
    max_time = float(data['max_time'])
    weight_energy = float(data['weight_energy'])
    weight_penalty = float(data['weight_penalty'])
    boundary = Table('boundary', data.get('boundary'))
    offset = Table('offset', data.get('offset'))
    box = Table('box', data.get('box'))
    tf = problem.variable('tf', lo=.1, hi=max_time)
    _k0, = grid(span(1, N))
    x = problem.variable('x', (_k0,))
    y = problem.variable('y', (_k0,))
    theta = problem.variable('theta', (_k0,))
    v = problem.variable('v', (_k0,), lo=-vmax, hi=vmax)
    phi = problem.variable('phi', (_k0,), lo=-phimax, hi=phimax)
    a = problem.variable('a', (_k0,), lo=-amax, hi=amax)
    w = problem.variable('w', (_k0,), lo=-wmax, hi=wmax)
    AX = pairs(data['AX'], N, D)
    AY = pairs(data['AY'], N, D)
    i, j = AX
    ux = problem.variable('ux', (i, j), lo=box[i,j,1], hi=box[i,j,2])
    i, j = AY
    uy = problem.variable('uy', (i, j), lo=box[i,j,3], hi=box[i,j,4])
    i, j = grid(span(1, N), span(1, D))
    cx = problem.define('cx', (i, j), ux.fill((i, j), x[i]+offset[j,1]*ca.cos(theta[i])-offset[j,2]*ca.sin(theta[i])))
    cy = problem.define('cy', (i, j), uy.fill((i, j), y[i]+offset[j,1]*ca.sin(theta[i])+offset[j,2]*ca.cos(theta[i])))
    h = problem.define('h', (), tf/(N-1))
    i, = grid(span(1, N-1))
    _sum1 = ca.sum1(( ((x[i+1]-x[i])/h-v[i]*ca.cos(theta[i]))**2+ ((y[i+1]-y[i])/h-v[i]*ca.sin(theta[i]))**2+ ((theta[i+1]-theta[i])/h-v[i]*ca.tan(phi[i])/lw)**2+ ((v[i+1]-v[i])/h-a[i])**2+((phi[i+1]-phi[i])/h-w[i])**2))
    dynamic_penalty = problem.define('dynamic_penalty', (), h*_sum1)
    i, j = grid(span(2, N), span(1, D))
    _sum2 = ca.sum1(( (cx[i,j]-x[i]-offset[j,1]*ca.cos(theta[i])+offset[j,2]*ca.sin(theta[i]))**2+ (cy[i,j]-y[i]-offset[j,1]*ca.sin(theta[i])-offset[j,2]*ca.cos(theta[i]))**2))
    geometry_penalty = problem.define('geometry_penalty', (), h*_sum2)
    heading_penalty = problem.define('heading_penalty', (), (ca.sin(theta[N])-ca.sin(boundary[6]))**2+(ca.cos(theta[N])-ca.cos(boundary[6]))**2)
    infeasibility = problem.define('infeasibility', (), dynamic_penalty+geometry_penalty+heading_penalty)
    i, = grid(span(1, N-1))
    _sum3 = ca.sum1((a[i]**2+(v[i]*w[i])**2))
    nominal_cost = problem.define('nominal_cost', (), tf+weight_energy*h*_sum3)

    i, = grid(span(1, N-1))
    _sum4 = ca.sum1((tf/(N-1))*weight_energy/weight_penalty*(a[i]**2+(v[i]*w[i])**2))
    i, = grid(span(1, N-1))
    _sum5 = ca.sum1((tf/(N-1))*( ((x[i+1]-x[i])*(N-1)/tf-v[i]*ca.cos(theta[i]))**2+ ((y[i+1]-y[i])*(N-1)/tf-v[i]*ca.sin(theta[i]))**2+ ((theta[i+1]-theta[i])*(N-1)/tf-v[i]*ca.tan(phi[i])/lw)**2+ ((v[i+1]-v[i])*(N-1)/tf-a[i])**2+((phi[i+1]-phi[i])*(N-1)/tf-w[i])**2))
    i, j = AX
    _sum6 = ca.sum1((tf/(N-1))*(ux[i,j]-x[i]-offset[j,1]*ca.cos(theta[i])+offset[j,2]*ca.sin(theta[i]))**2)
    i, j = AY
    _sum7 = ca.sum1((tf/(N-1))*(uy[i,j]-y[i]-offset[j,1]*ca.sin(theta[i])-offset[j,2]*ca.cos(theta[i]))**2)
    _objective_compound_cost = problem.define('compound_cost', (), tf/weight_penalty + _sum4+ _sum5+ _sum6+ _sum7+ (ca.sin(theta[N])-ca.sin(boundary[6]))**2+(ca.cos(theta[N])-ca.cos(boundary[6]))**2)

    problem.bound('start_x', 'x', (1,), lo=boundary[1], hi=boundary[1])
    problem.bound('start_y', 'y', (1,), lo=boundary[2], hi=boundary[2])
    problem.bound('start_theta', 'theta', (1,), lo=boundary[3], hi=boundary[3])
    problem.bound('finish_x', 'x', (N,), lo=boundary[4], hi=boundary[4])
    problem.bound('finish_y', 'y', (N,), lo=boundary[5], hi=boundary[5])
    problem.bound('start_v', 'v', (1,), lo=0, hi=0)
    problem.bound('finish_v', 'v', (N,), lo=0, hi=0)
    problem.bound('start_phi', 'phi', (1,), lo=0, hi=0)
    problem.bound('start_a', 'a', (1,), lo=0, hi=0)
    problem.bound('finish_a', 'a', (N,), lo=0, hi=0)
    problem.bound('start_w', 'w', (1,), lo=0, hi=0)
    problem.bound('finish_w', 'w', (N,), lo=0, hi=0)

    return problem.finish(_objective_compound_cost)
