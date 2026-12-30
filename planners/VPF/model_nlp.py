"""VPF model — CasADi transcription.

Zhang et al. (2021), equations (7), (9), (17) and Appendix A.
"""
import casadi as ca
import numpy as np

from parking_nlp import Model, Table, span, grid, expand, reduce_rows, pairs


def build(data, initial):
    problem = Model(initial)

    N = float(data['N'])
    problem.check('N', N, integer=True, minimum=2)
    lw = float(data['lw'])
    vmax = float(data['vmax'])
    amax = float(data['amax'])
    phimax = float(data['phimax'])
    wmax = float(data['wmax'])
    jerkmax = float(data['jerkmax'])
    alpha = float(data['alpha'])
    problem.check('alpha', alpha, minimum=1)
    min_time = float(data['min_time'])
    max_time = float(data['max_time'])
    bx = Table('bx', data.get('bx'))
    body_y = Table('body_y', data.get('body_y'))
    boundary = Table('boundary', data.get('boundary'))
    h = problem.variable('h', lo=min_time/N, hi=max_time/N)
    _k0, = grid(span(0, N))
    x = problem.variable('x', (_k0,))
    y = problem.variable('y', (_k0,))
    theta = problem.variable('theta', (_k0,))
    v = problem.variable('v', (_k0,), lo=-vmax, hi=vmax)
    _k0, = grid(span(0, N-1))
    a = problem.variable('a', (_k0,), lo=-amax, hi=amax)
    phi = problem.variable('phi', (_k0,), lo=-phimax, hi=phimax)
    i, = grid(span(0, N-1))
    kap = problem.define('kap', (i,), ca.tan(phi[i])/lw)
    vm = problem.define('vm', (i,), v[i]+h/2*a[i])
    ve = problem.define('ve', (i,), v[i]+h*a[i])
    th2 = problem.define('th2', (i,), theta[i]+h/2*v[i]*kap[i])
    th3 = problem.define('th3', (i,), theta[i]+h/2*vm[i]*kap[i])
    th4 = problem.define('th4', (i,), theta[i]+h*vm[i]*kap[i])

    _objective_cost = problem.define('cost', (), N*h)

    problem.constrain('x_flow', (x[i+1]) - (x[i]+h/6*(v[i]*ca.cos(theta[i])+2*vm[i]*ca.cos(th2[i])+2*vm[i]*ca.cos(th3[i])+ve[i]*ca.cos(th4[i]))))
    problem.constrain('y_flow', (y[i+1]) - (y[i]+h/6*(v[i]*ca.sin(theta[i])+2*vm[i]*ca.sin(th2[i])+2*vm[i]*ca.sin(th3[i])+ve[i]*ca.sin(th4[i]))))
    problem.constrain('theta_flow', (theta[i+1]) - (theta[i]+h*vm[i]*kap[i]))
    problem.constrain('velocity_flow', (v[i+1]) - (ve[i]))
    i, = grid(span(0, N-2))
    problem.constrain('jerk', (a[i+1]-a[i])/h, lo=-jerkmax, hi=jerkmax)
    problem.constrain('steering_rate', (phi[i+1]-phi[i])/h, lo=-wmax, hi=wmax)
    problem.bound('start_x', 'x', (0,), lo=boundary[1], hi=boundary[1])
    problem.bound('start_y', 'y', (0,), lo=boundary[2], hi=boundary[2])
    problem.constrain('start_theta', ca.atan2(ca.sin(theta[0]-boundary[3]),ca.cos(theta[0]-boundary[3])), lo=0, hi=0)
    problem.bound('start_v', 'v', (0,), lo=0, hi=0)
    problem.bound('start_steering', 'phi', (0,), lo=0, hi=0)
    problem.bound('goal_x', 'x', (N,), lo=boundary[4], hi=boundary[4])
    problem.bound('goal_y', 'y', (N,), lo=boundary[5], hi=boundary[5])
    problem.constrain('goal_theta', ca.atan2(ca.sin(theta[N]-boundary[6]),ca.cos(theta[N]-boundary[6])), lo=0, hi=0)
    problem.bound('goal_v', 'v', (N,), lo=0, hi=0)
    i, j = grid(span(0, N), span(1, 4))
    px = problem.define('px', (i, j), x[i]+ca.cos(theta[i])*bx[j]-ca.sin(theta[i])*alpha*body_y[j])
    py = problem.define('py', (i, j), y[i]+ca.sin(theta[i])*bx[j]+ca.cos(theta[i])*alpha*body_y[j])
    n_support = float(data['n_support'])
    problem.check('n_support', n_support, integer=True, minimum=1)
    knot = Table('knot', data.get('knot'))
    problem.check('knot', data.get('knot', {}), integer=True)
    normal_x = Table('normal_x', data.get('normal_x'))
    normal_y = Table('normal_y', data.get('normal_y'))
    lower = Table('lower', data.get('lower'))
    support_guard = float(data['support_guard'])
    problem.check('support_guard', support_guard, positive=True)
    row, corner = grid(span(1, n_support), span(1, 4))
    problem.constrain('frame_support', normal_x[row]*px[knot[row],corner]+normal_y[row]*py[knot[row],corner], lo=lower[row]+support_guard, hi=np.inf)

    return problem.finish(_objective_cost)
