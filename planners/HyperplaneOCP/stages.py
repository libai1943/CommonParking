"""Initialize continuous-time support-plane margins on each RK4 interval."""
from math import cos, tan


def seed(data, initial):
    values = dict(initial)
    for name in ("sv", "sp", "sa", "sw", "reserve"):
        values[name] = {}
    r = data["radius"]
    lw = data["lw"]
    h = values["h"]
    for i in range(int(data["N"])):
        v = max(abs(values["v"][i,]), abs(values["v"][i+1,]))
        phi = max(abs(values["phi"][i,]), abs(values["phi"][i+1,]))
        a = abs(values["a"][i,])
        w = abs(values["omega"][i,])
        values["sv"][i,] = v
        values["sp"][i,] = phi
        values["sa"][i,] = a
        values["sw"][i,] = w
        curvature = tan(phi) / lw
        envelope = a + v**2 * curvature + r * (
            a * curvature + v * w / (lw * cos(phi)**2) + (v * curvature)**2
        )
        delta = values["theta"][i+1,] - values["theta"][i,]
        values["reserve"][i,] = max(r * delta**2, h**2 * envelope) / 8 + data["support_tol"]
    return values
