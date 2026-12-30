"""TriangleArea model — CasADi transcription.

Triangle-area polygon separation. Multiple polygons share the same area constraints.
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
    AX = problem.variable('AX', (i,))
    AY = problem.variable('AY', (i,))
    BX = problem.variable('BX', (i,))
    BY = problem.variable('BY', (i,))
    CX = problem.variable('CX', (i,))
    CY = problem.variable('CY', (i,))
    DX = problem.variable('DX', (i,))
    DY = problem.variable('DY', (i,))
    problem.constrain('RELATIONSHIP_AX', (AX[i] ) - ( x[i] + (lf+lw) * ca.cos(theta[i]) - 0.5*lb * ca.sin(theta[i])))
    problem.constrain('RELATIONSHIP_AY', (AY[i] ) - ( y[i] + (lf+lw) * ca.sin(theta[i]) + 0.5*lb * ca.cos(theta[i])))
    problem.constrain('RELATIONSHIP_BX', (BX[i] ) - ( x[i] + (lf+lw) * ca.cos(theta[i]) + 0.5*lb * ca.sin(theta[i])))
    problem.constrain('RELATIONSHIP_BY', (BY[i] ) - ( y[i] + (lf+lw) * ca.sin(theta[i]) - 0.5*lb * ca.cos(theta[i])))
    problem.constrain('RELATIONSHIP_CX', (CX[i] ) - ( x[i] - lr * ca.cos(theta[i]) + 0.5*lb * ca.sin(theta[i])))
    problem.constrain('RELATIONSHIP_CY', (CY[i] ) - ( y[i] - lr * ca.sin(theta[i]) - 0.5*lb * ca.cos(theta[i])))
    problem.constrain('RELATIONSHIP_DX', (DX[i] ) - ( x[i] - lr * ca.cos(theta[i]) - 0.5*lb * ca.sin(theta[i])))
    problem.constrain('RELATIONSHIP_DY', (DY[i] ) - ( y[i] - lr * ca.sin(theta[i]) + 0.5*lb * ca.cos(theta[i])))
    i, m = grid(span(1, nfe), span(1, M))
    _row, j = expand((i, m), first[m], last[m])
    _sum1 = reduce_rows(_row, len(i), 0.5 * ca.fabs((Obstacle[j,1]-AX[i[_row]])*(Obstacle[following[j],2]-AY[i[_row]])-(Obstacle[j,2]-AY[i[_row]])*(Obstacle[following[j],1]-AX[i[_row]])))
    problem.constrain('EQ_A_OUTSIDE_OBSTACLE', _sum1, lo=area[m] + area_epsilon, hi=np.inf)
    _row, j = expand((i, m), first[m], last[m])
    _sum2 = reduce_rows(_row, len(i), 0.5 * ca.fabs((Obstacle[j,1]-BX[i[_row]])*(Obstacle[following[j],2]-BY[i[_row]])-(Obstacle[j,2]-BY[i[_row]])*(Obstacle[following[j],1]-BX[i[_row]])))
    problem.constrain('EQ_B_OUTSIDE_OBSTACLE', _sum2, lo=area[m] + area_epsilon, hi=np.inf)
    _row, j = expand((i, m), first[m], last[m])
    _sum3 = reduce_rows(_row, len(i), 0.5 * ca.fabs((Obstacle[j,1]-CX[i[_row]])*(Obstacle[following[j],2]-CY[i[_row]])-(Obstacle[j,2]-CY[i[_row]])*(Obstacle[following[j],1]-CX[i[_row]])))
    problem.constrain('EQ_C_OUTSIDE_OBSTACLE', _sum3, lo=area[m] + area_epsilon, hi=np.inf)
    _row, j = expand((i, m), first[m], last[m])
    _sum4 = reduce_rows(_row, len(i), 0.5 * ca.fabs((Obstacle[j,1]-DX[i[_row]])*(Obstacle[following[j],2]-DY[i[_row]])-(Obstacle[j,2]-DY[i[_row]])*(Obstacle[following[j],1]-DX[i[_row]])))
    problem.constrain('EQ_D_OUTSIDE_OBSTACLE', _sum4, lo=area[m] + area_epsilon, hi=np.inf)
    i, j = grid(span(1, nfe), span(1, ngrids))
    problem.constrain('EQ_OBSTACLE_OUTSIDE_ABCD', 0.5 * ca.fabs((AX[i]-Obstacle[j,1])*(BY[i]-Obstacle[j,2])-(AY[i]-Obstacle[j,2])*(BX[i]-Obstacle[j,1])) + 0.5 * ca.fabs((BX[i]-Obstacle[j,1])*(CY[i]-Obstacle[j,2])-(BY[i]-Obstacle[j,2])*(CX[i]-Obstacle[j,1])) + 0.5 * ca.fabs((CX[i]-Obstacle[j,1])*(DY[i]-Obstacle[j,2])-(CY[i]-Obstacle[j,2])*(DX[i]-Obstacle[j,1])) + 0.5 * ca.fabs((DX[i]-Obstacle[j,1])*(AY[i]-Obstacle[j,2])-(DY[i]-Obstacle[j,2])*(AX[i]-Obstacle[j,1])), lo=(lf+lw+lr)*lb + area_epsilon, hi=np.inf)

    return problem.finish(_objective_obj)
