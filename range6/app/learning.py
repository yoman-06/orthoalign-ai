import ctypes as ct
import numpy as np
from pathlib import Path
from .control import Z,valid
A=[1,2,4,5]
AMP=np.array([9.5,2.08,1.,3.13])
Q=np.eye(6)[A]*AMP[:,None]
AUTO=np.eye(6)[[0,1,2,5,4,3]]*np.array([5.4,9.8,2.12,3.2,1.03,7.79])[:,None]
lib=ct.CDLL(str(Path(__file__).resolve().parents[1]/'engines/ik.so'))
vec=ct.c_double*6
lib.route.argtypes=lib.project4.argtypes=[vec,vec]
lib.project4.restype=ct.c_double
def safe(a,b):
    return all(valid(p) for p in (a,b)) and bool(lib.route(vec(*a),vec(*b)))
def limit(q,d):
    if d.shape!=(6,) or not np.isfinite(d).all() or d[3]!=0:raise ValueError('Commande invalide')
    p=vec(*np.round(q+d,4))
    k=lib.project4(vec(*q),p)
    if k<0:return q.copy(),0.
    t=np.array(p)
    if safe(q,t) and safe(t,Z):return t,k
    for _ in range(12):
        k*=.8;t=np.round(q+k*d,4)
        if safe(q,t) and safe(t,Z):return t,k
    return q.copy(),0.
lib.pathAt.argtypes=[vec,vec,ct.c_int]
lib.allowed.argtypes=[vec,ct.c_int]
def path(a,b,r):
    return safe(a,b) and bool(lib.pathAt(vec(*a),vec(*b),r))
def space(a,r):return bool(lib.allowed(vec(*a),r))

ticks6=ct.c_int*6
lib.predictTicks.argtypes=[vec,ticks6]
lib.predictTicks.restype=ct.c_int
def pwm6(p):
    out=ticks6()
    if not lib.predictTicks(vec(*p),out):return None
    return tuple(out)
