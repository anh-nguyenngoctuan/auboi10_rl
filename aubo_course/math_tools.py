import numpy as np 

def distance(current, target):
    current = np.asarray(current, dtype=float)
    target = np.asarray(target, dtype=float)
    error = target - current
    return float(np.linalg.norm(error))

def quintic (q0, q1, T, t):
    if T <=0:
        raise ValueError("T must b positive")

    u = np.clip(np.asarray(t, dtype=float)/T, 0, 1)
    delta = q1 - q0
    s = 10*u**3 - 15*u**4 + 6*u**5
    ds = (30*u**2 - 60*u**3 + 30*u**4) / T
    dds = (60*u - 180*u**2 + 120*u**3) / T**2
    ddds = (60 - 360*u + 360*u**2) / T**3

    q = q0 + delta*s
    v = delta*ds
    a = delta*dds
    j = delta*ddds

    return q, v, a, j