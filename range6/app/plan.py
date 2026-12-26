from .learning import safe,space,Z,limit
import numpy as np
PLAN=[]
for x in (2.,3.2,4.4,5.4):
    for y in (-2.4,-1.8,-1.,1.,1.8,2.4):
        for z,p,w in ((-.55,0,0),(.55,0,0),(-.10,.10,-.95),(.10,-.10,.95)):
            q=np.array([x,y,z,0.,p,w])
            for factor in (1,.94,.89,.84,.79,.74,.69):
                q[0]=round(x*factor,4)
                if space(q,120) and safe(Z,q) and safe(q,Z):PLAN.append(q.copy());break
