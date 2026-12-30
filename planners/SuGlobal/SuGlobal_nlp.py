"""SuGlobal SuGlobal — CasADi transcription.

CommonParking TriangleArea polygon geometry and Euler discretization, extended for Su et al.
"""
import casadi as ca
import numpy as np

from parking_nlp import Model, Table, span, grid, expand, reduce_rows, pairs


def build(data, initial):
    problem = Model(initial)

    BasicParameters = Table('BasicParameters', data.get('BasicParameters'))
    lw = BasicParameters[1]
    lf = BasicParameters[2]
    lr = BasicParameters[3]
    lb = BasicParameters[4]
    vmax = BasicParameters[5]
    vmin = BasicParameters[6]
    amax = BasicParameters[7]
    amin = BasicParameters[8]
    phimax = BasicParameters[9]
    wmax = BasicParameters[10]
    nfe = BasicParameters[11]
    ngrids = BasicParameters[12]
    x0 = BasicParameters[13]
    y0 = BasicParameters[14]
    theta0 = BasicParameters[15]
    xf = BasicParameters[16]
    yf = BasicParameters[17]
    thetaf = BasicParameters[18]
    M = float(data['M'])
    problem.check('M', M, integer=True, minimum=1)
    first = Table('first', data.get('first'))
    problem.check('first', data.get('first', {}), integer=True)
    last = Table('last', data.get('last'))
    problem.check('last', data.get('last', {}), integer=True)
    following = Table('following', data.get('following'))
    problem.check('following', data.get('following', {}), integer=True)
    area = Table('area', data.get('area'))
    area_epsilon = float(data.get('area_epsilon', 0.01))
    tf = problem.variable('tf', lo=0.1)
    hi = problem.define('hi', (), tf / (nfe - 1))
    Obstacle = Table('Obstacle', data.get('Obstacle'))
    i, = grid(span(1, nfe))
    x = problem.variable('x', (i,))
    y = problem.variable('y', (i,))
    theta = problem.variable('theta', (i,))
    v = problem.variable('v', (i,))
    a = problem.variable('a', (i,))
    phi = problem.variable('phi', (i,))
    w = problem.variable('w', (i,))
    wj = float(data.get('wj', 0.1))
    problem.check('wj', wj, minimum=0)
    ww = float(data.get('ww', 1))
    problem.check('ww', ww, minimum=0)
    _k0, = grid(span(1, nfe-1))
    jerk = problem.variable('jerk', (_k0,))
    i, = grid(span(1, nfe-1))
    problem.constrain('a_state', (a[i+1]) - (a[i]+hi*jerk[i]))
    problem.bound('initial_a', 'a', (1,), lo=0, hi=0)

    i, = grid(span(1, nfe-1))
    _sum1 = ca.sum1((hi*(wj*jerk[i]**2 + ww*w[i]**2)))
    _objective_obj = problem.define('obj', (), tf + _sum1)

    problem.bound('time_limit_common', 'tf', (), lo=-np.inf, hi=100)
    i, = grid(span(2, nfe))
    problem.constrain('DIFF_dxdt', (x[i] ) - ( x[i-1] + hi * v[i-1] * ca.cos(theta[i-1])))
    problem.constrain('DIFF_dydt', (y[i] ) - ( y[i-1] + hi * v[i-1] * ca.sin(theta[i-1])))
    problem.constrain('DIFF_dthetadt', (theta[i] ) - ( theta[i-1] + hi * ca.tan(phi[i-1]) * v[i-1] / lw))
    problem.constrain('DIFF_dvdt', (v[i] ) - ( v[i-1] + hi * a[i-1]))
    problem.constrain('DIFF_dphidt', (phi[i] ) - ( phi[i-1] + hi * w[i-1]))
    i, = grid(span(1, nfe))
    problem.bound('Bonds_phi', 'phi', (i,), lo=-phimax, hi=phimax)
    problem.bound('Bonds_v', 'v', (i,), lo=vmin, hi=vmax)
    problem.bound('Bonds_w', 'w', (i,), lo=-wmax, hi=wmax)
    problem.bound('Bonds_a', 'a', (i,), lo=amin, hi=amax)
    problem.bound('EQ_init_x', 'x', (1,), lo=x0, hi=x0)
    problem.bound('EQ_init_y', 'y', (1,), lo=y0, hi=y0)
    problem.bound('EQ_init_theta', 'theta', (1,), lo=theta0, hi=theta0)
    problem.bound('EQ_init_v', 'v', (1,), lo=0, hi=0)
    problem.bound('EQ_init_phi', 'phi', (1,), lo=0, hi=0)
    problem.bound('EQ_end_x', 'x', (nfe,), lo=xf, hi=xf)
    problem.bound('EQ_end_y', 'y', (nfe,), lo=yf, hi=yf)
    problem.bound('EQ_end_theta', 'theta', (nfe,), lo=thetaf, hi=thetaf)
    problem.bound('EQ_end_v', 'v', (nfe,), lo=0, hi=0)
    problem.bound('EQ_end_w', 'w', (nfe,), lo=0, hi=0)
    problem.bound('EQ_end_a', 'a', (nfe,), lo=0, hi=0)
    AX = problem.define('AX', (i,), x[i] + (lf+lw) * ca.cos(theta[i]) - 0.5*lb * ca.sin(theta[i]))
    AY = problem.define('AY', (i,), y[i] + (lf+lw) * ca.sin(theta[i]) + 0.5*lb * ca.cos(theta[i]))
    BX = problem.define('BX', (i,), x[i] + (lf+lw) * ca.cos(theta[i]) + 0.5*lb * ca.sin(theta[i]))
    BY = problem.define('BY', (i,), y[i] + (lf+lw) * ca.sin(theta[i]) - 0.5*lb * ca.cos(theta[i]))
    CX = problem.define('CX', (i,), x[i] - lr * ca.cos(theta[i]) + 0.5*lb * ca.sin(theta[i]))
    CY = problem.define('CY', (i,), y[i] - lr * ca.sin(theta[i]) - 0.5*lb * ca.cos(theta[i]))
    DX = problem.define('DX', (i,), x[i] - lr * ca.cos(theta[i]) - 0.5*lb * ca.sin(theta[i]))
    DY = problem.define('DY', (i,), y[i] - lr * ca.sin(theta[i]) + 0.5*lb * ca.cos(theta[i]))
    body_edge = Table('body_edge', data.get('body_edge'))
    obstacle_edge = Table('obstacle_edge', data.get('obstacle_edge'))
    idx, corner = grid(span(1, nfe), span(1, 4))
    corner_x = problem.define('corner_x', (idx, corner), ca.if_else(corner==1, AX[idx], ca.if_else(corner==2, BX[idx], ca.if_else(corner==3, CX[idx], DX[idx]))))
    corner_y = problem.define('corner_y', (idx, corner), ca.if_else(corner==1, AY[idx], ca.if_else(corner==2, BY[idx], ca.if_else(corner==3, CY[idx], DY[idx]))))
    idx, obstacle, corner = grid(span(1, nfe), span(1, M), span(1, 4))
    problem.constrain('triangle_corner', body_edge[idx,obstacle,corner,1]*corner_x[idx,corner]+body_edge[idx,obstacle,corner,2]*corner_y[idx,corner]+body_edge[idx,obstacle,corner,3], lo=area_epsilon, hi=np.inf)
    idx, vertex = grid(span(1, nfe), span(1, ngrids))
    problem.constrain('triangle_vertex', obstacle_edge[idx,vertex,1]*((Obstacle[vertex,1]-x[idx])*ca.cos(theta[idx])+(Obstacle[vertex,2]-y[idx])*ca.sin(theta[idx])) +obstacle_edge[idx,vertex,2]*((Obstacle[vertex,2]-y[idx])*ca.cos(theta[idx])-(Obstacle[vertex,1]-x[idx])*ca.sin(theta[idx])) +obstacle_edge[idx,vertex,3], lo=area_epsilon, hi=np.inf)

    return problem.finish(_objective_obj)
