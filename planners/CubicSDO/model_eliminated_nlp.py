"""CubicSDO model_eliminated — CasADi transcription.

Three-stage simultaneous collocation on equal time samples. Polygon avoidance via the CommonParking area branches.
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

    _objective_obj = problem.define('obj', (), tf)

    problem.bound('time_limit_common', 'tf', (), lo=-np.inf, hi=100)
    gamma = float(data['gamma'])
    krate = float(data['krate'])
    _k0, = grid(span(2, nfe))
    jerk = problem.variable('jerk', (_k0,), lo=-gamma, hi=gamma)
    i, = grid(span(2, nfe, 3))
    problem.constrain('colloc_x_1', ((-2)*x[i-1+0] + (-3)*x[i-1+1] + (6)*x[i-1+2] + (-1)*x[i-1+3]) - (6*hi*(v[i]*ca.cos(theta[i]))))
    problem.constrain('colloc_y_1', ((-2)*y[i-1+0] + (-3)*y[i-1+1] + (6)*y[i-1+2] + (-1)*y[i-1+3]) - (6*hi*(v[i]*ca.sin(theta[i]))))
    problem.constrain('colloc_theta_1', ((-2)*theta[i-1+0] + (-3)*theta[i-1+1] + (6)*theta[i-1+2] + (-1)*theta[i-1+3]) - (6*hi*(v[i]*ca.tan(phi[i])/lw)))
    problem.constrain('colloc_v_1', ((-2)*v[i-1+0] + (-3)*v[i-1+1] + (6)*v[i-1+2] + (-1)*v[i-1+3]) - (6*hi*(a[i])))
    problem.constrain('colloc_phi_1', ((-2)*phi[i-1+0] + (-3)*phi[i-1+1] + (6)*phi[i-1+2] + (-1)*phi[i-1+3]) - (6*hi*(w[i])))
    problem.constrain('colloc_a_1', ((-2)*a[i-1+0] + (-3)*a[i-1+1] + (6)*a[i-1+2] + (-1)*a[i-1+3]) - (6*hi*(jerk[i])))
    i, = grid(span(3, nfe, 3))
    problem.constrain('colloc_x_2', ((1)*x[i-2+0] + (-6)*x[i-2+1] + (3)*x[i-2+2] + (2)*x[i-2+3]) - (6*hi*(v[i]*ca.cos(theta[i]))))
    problem.constrain('colloc_y_2', ((1)*y[i-2+0] + (-6)*y[i-2+1] + (3)*y[i-2+2] + (2)*y[i-2+3]) - (6*hi*(v[i]*ca.sin(theta[i]))))
    problem.constrain('colloc_theta_2', ((1)*theta[i-2+0] + (-6)*theta[i-2+1] + (3)*theta[i-2+2] + (2)*theta[i-2+3]) - (6*hi*(v[i]*ca.tan(phi[i])/lw)))
    problem.constrain('colloc_v_2', ((1)*v[i-2+0] + (-6)*v[i-2+1] + (3)*v[i-2+2] + (2)*v[i-2+3]) - (6*hi*(a[i])))
    problem.constrain('colloc_phi_2', ((1)*phi[i-2+0] + (-6)*phi[i-2+1] + (3)*phi[i-2+2] + (2)*phi[i-2+3]) - (6*hi*(w[i])))
    problem.constrain('colloc_a_2', ((1)*a[i-2+0] + (-6)*a[i-2+1] + (3)*a[i-2+2] + (2)*a[i-2+3]) - (6*hi*(jerk[i])))
    i, = grid(span(4, nfe, 3))
    problem.constrain('colloc_x_3', ((-2)*x[i-3+0] + (9)*x[i-3+1] + (-18)*x[i-3+2] + (11)*x[i-3+3]) - (6*hi*(v[i]*ca.cos(theta[i]))))
    problem.constrain('colloc_y_3', ((-2)*y[i-3+0] + (9)*y[i-3+1] + (-18)*y[i-3+2] + (11)*y[i-3+3]) - (6*hi*(v[i]*ca.sin(theta[i]))))
    problem.constrain('colloc_theta_3', ((-2)*theta[i-3+0] + (9)*theta[i-3+1] + (-18)*theta[i-3+2] + (11)*theta[i-3+3]) - (6*hi*(v[i]*ca.tan(phi[i])/lw)))
    problem.constrain('colloc_v_3', ((-2)*v[i-3+0] + (9)*v[i-3+1] + (-18)*v[i-3+2] + (11)*v[i-3+3]) - (6*hi*(a[i])))
    problem.constrain('colloc_phi_3', ((-2)*phi[i-3+0] + (9)*phi[i-3+1] + (-18)*phi[i-3+2] + (11)*phi[i-3+3]) - (6*hi*(w[i])))
    problem.constrain('colloc_a_3', ((-2)*a[i-3+0] + (9)*a[i-3+1] + (-18)*a[i-3+2] + (11)*a[i-3+3]) - (6*hi*(jerk[i])))
    i, = grid(span(2, nfe))
    problem.constrain('kdot', w[i]/(lw*ca.cos(phi[i])**2), lo=-krate, hi=krate)
    problem.bound('a_init', 'a', (1,), lo=0, hi=0)
    problem.bound('w_ini', 'w', (1,), lo=0, hi=0)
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
    i, = grid(span(1, nfe-3, 3))
    problem.constrain('bernstein_phi0_upper', (((-11)*phi[i+0] + (18)*phi[i+1] + (-9)*phi[i+2] + (2)*phi[i+3])/6 ) - ( wmax*hi), lo=-np.inf, hi=0)
    problem.constrain('bernstein_phi0_lower', (((-11)*phi[i+0] + (18)*phi[i+1] + (-9)*phi[i+2] + (2)*phi[i+3])/6 ) - ( -wmax*hi), lo=0, hi=np.inf)
    problem.constrain('bernstein_phi1_upper', (((7)*phi[i+0] + (-27)*phi[i+1] + (27)*phi[i+2] + (-7)*phi[i+3])/6 ) - ( wmax*hi), lo=-np.inf, hi=0)
    problem.constrain('bernstein_phi1_lower', (((7)*phi[i+0] + (-27)*phi[i+1] + (27)*phi[i+2] + (-7)*phi[i+3])/6 ) - ( -wmax*hi), lo=0, hi=np.inf)
    problem.constrain('bernstein_v0_upper', (((-11)*v[i+0] + (18)*v[i+1] + (-9)*v[i+2] + (2)*v[i+3])/6 ) - ( amax*hi), lo=-np.inf, hi=0)
    problem.constrain('bernstein_v0_lower', (((-11)*v[i+0] + (18)*v[i+1] + (-9)*v[i+2] + (2)*v[i+3])/6 ) - ( amin*hi), lo=0, hi=np.inf)
    problem.constrain('bernstein_v1_upper', (((7)*v[i+0] + (-27)*v[i+1] + (27)*v[i+2] + (-7)*v[i+3])/6 ) - ( amax*hi), lo=-np.inf, hi=0)
    problem.constrain('bernstein_v1_lower', (((7)*v[i+0] + (-27)*v[i+1] + (27)*v[i+2] + (-7)*v[i+3])/6 ) - ( amin*hi), lo=0, hi=np.inf)

    return problem.finish(_objective_obj)
