import numpy as np
import random
Z=np.zeros(6)
axes=[0,1,2,4,5]
BASE=np.array([3.5,0,0,0,0,0])
H=np.array([1.7,2.5,1.8,1.25,1.5])
def single(i,x):
    q=Z.copy();q[i]=x;return q
def valid(q):
    x,y,z,r,p,w=q
    return (np.isfinite(q).all() and -2<=x<=11.3 and (x>=0 or (abs(y)<=.65 and abs(z)<=.4 and abs(r)<=.01 and abs(p)<=.18 and abs(w)<=.4)) and abs(y)<=18.4 and -17.6<=z<=23.6 and abs(r)<=17.1 and -7.9<=p<=11.3 and abs(w)<=8.1
            and 5+x-.24*(abs(p)+abs(w))-.91*(abs(z)+1.8*abs(p)+.21*abs(r))>=2)
