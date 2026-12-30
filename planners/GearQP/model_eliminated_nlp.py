"""GearQP model_eliminated — CasADi transcription.

Fixed gear runs and corner corridors. Reduce only analytically fixed rows.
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
    problem.bound('time_limit_common', 'tf', (), lo=-np.inf, hi=100)
    # v1 = a1 = a2 = w1 = 0 and a[N-1] = v[N] = 0. Forward
    # Euler therefore determines the following seven quantities exactly.
    n = int(nfe)
    if n < 5 or lw <= 0:
        raise ValueError('Invalid GearQP dimensions or wheelbase')
    for state, value in (('x', x0), ('y', y0), ('theta', theta0), ('phi', 0)):
        problem.bound('fixed_start_' + state, state, (2,), lo=value, hi=value)
    problem.bound('fixed_speed', 'v', (np.array([2, 3, n-1]),), lo=0, hi=0)
    i, = grid(span(3, nfe))
    problem.constrain('DIFF_dxdt', (x[i] ) - ( x[i-1] + hi * v[i-1] * ca.cos(theta[i-1])))
    problem.constrain('DIFF_dydt', (y[i] ) - ( y[i-1] + hi * v[i-1] * ca.sin(theta[i-1])))
    problem.constrain('DIFF_dthetadt', (theta[i] ) - ( theta[i-1] + hi * ca.tan(phi[i-1]) * v[i-1] / lw))
    i, = grid(span(4, nfe-1))
    problem.constrain('DIFF_dvdt', (v[i] ) - ( v[i-1] + hi * a[i-1]))
    i, = grid(span(3, nfe))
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
    nr = float(data['nr'])
    problem.check('nr', nr, integer=True)
    cut = Table('cut', data.get('cut'))
    problem.check('cut', data.get('cut', {}), integer=True)
    direction = Table('direction', data.get('direction'))
    minrun = float(data['minrun'])
    preferred = float(data['preferred'])
    jerk = float(data['jerk'])
    friction = float(data['friction'])
    b1 = Table('b1', data.get('b1'))
    b2 = Table('b2', data.get('b2'))
    b3 = Table('b3', data.get('b3'))
    b4 = Table('b4', data.get('b4'))
    i, j = grid(span(1, nfe), span(1, 4))
    corner_x = problem.define('corner_x', (i, j), ca.if_else(j==1, AX[i], ca.if_else(j==2, BX[i], ca.if_else(j==3, CX[i], DX[i]))))
    corner_y = problem.define('corner_y', (i, j), ca.if_else(j==1, AY[i], ca.if_else(j==2, BY[i], ca.if_else(j==3, CY[i], DY[i]))))
    # Reject an infeasible fixed corner explicitly, before removing its
    # constant constraints. The x and y rows use the same corner ordering.
    f, k = grid(np.array([1, 2, n]), span(1, 4))
    ang = np.where(f == n, thetaf, theta0)
    dx = np.where(k <= 2, lf + lw, -lr)
    dy = np.where((k == 1) | (k == 4), lb/2, -lb/2)
    cx = np.where(f == n, xf, x0) + dx*np.cos(ang) - dy*np.sin(ang)
    cy = np.where(f == n, yf, y0) + dx*np.sin(ang) + dy*np.cos(ang)
    idx = (k-1)*n + f
    if not np.all((b1[idx] <= cx) & (cx <= b2[idx]) & (b3[idx] <= cy) & (cy <= b4[idx])):
        raise ValueError('Fixed corner outside the supplied GearQP corridor')
    i, j = grid(span(3, nfe-1), span(1, 4))
    problem.constrain('xminmax', corner_x[i,j], lo=b1[(j-1)*nfe+i], hi=b2[(j-1)*nfe+i])
    problem.constrain('yminmax', corner_y[i,j], lo=b3[(j-1)*nfe+i], hi=b4[(j-1)*nfe+i])
    problem.bound('initial_a', 'a', (1,), lo=0, hi=0)
    problem.bound('initial_w', 'w', (1,), lo=0, hi=0)
    problem.bound('fixed_acceleration', 'a', (np.array([2, n-1]),), lo=0, hi=0)
    if jerk < 0 or friction < 0:
        raise ValueError('Negative GearQP jerk or friction limit')
    i, = grid(span(2, nfe-2))
    problem.constrain('jerk_limit', (a[i+1]-a[i])/hi, lo=-jerk, hi=jerk)
    stops = np.asarray(cut[span(2, nr)], dtype=int)
    stationary = np.union1d([1, 2, 3, n-1, n], stops)
    i = np.setdiff1d(span(1, nfe), stationary)
    problem.constrain('roll', v[i]**2*ca.tan(phi[i])/lw, lo=-9.8*friction, hi=9.8*friction)
    j, = grid(span(1, nr))
    _row, i = expand((j,), cut[j]+1, cut[j+1]-1)
    j = j[_row]
    # Merging sign restrictions into speed bounds avoids inequalities
    # without a strict interior at nodes already fixed to zero speed.
    problem.bound('signs', 'v', (i,), lo=np.where(direction[j] > 0, 0, -np.inf),
                  hi=np.where(direction[j] < 0, 0, np.inf))
    if stops.size:
        problem.bound('stopped', 'v', (stops,), lo=0, hi=0)
    j, = grid(span(1, nr))
    _row, i = expand((j,), cut[j], cut[j+1]-1)
    _sum1 = reduce_rows(_row, len(j), v[i])
    dist = problem.define('dist', (j,), direction[j]*hi*(_sum1))
    problem.constrain('minseg', dist[j], lo=minrun, hi=np.inf)
    delta = problem.define('delta', (j,), dist[j]-preferred)

    i, = grid(span(1, nfe))
    _sum2 = ca.sum1((a[i]**2+phi[i]**2+w[i]**2))
    j, = grid(span(1, nr))
    j = j[direction[j]<0]
    _sum3 = ca.sum1((delta[j]/(1+ca.exp(-delta[j]))+0.278464542761074)**2)
    _objective_objective = problem.define('objective', (), tf+0.05*(_sum2)+ (_sum3))


    return problem.finish(_objective_objective)
