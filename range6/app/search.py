"""Commande différentielle à partir des deux images, sans index de scénario."""
from pathlib import Path
import numpy as np
from .learning import limit,path
J=np.loadtxt(Path(__file__).with_name('response.txt'))
norm=lambda e:float(np.linalg.norm(e))
def propose(q,err,r,gain,model):
    # L'ESP32 reçoit une cible absolue. Résolution amortie sur les 5 axes observables.
    caps=np.array([2.4,6.0,2.,1.06,1.75]) if r==180 else np.array([.55,1.7,.65,.38,.6])
    weights=np.array([1.,1.,1,1,.8,.8])
    M=weights[:,None]*model*caps
    u=np.linalg.solve(M.T@M+4*np.eye(5),-M.T@(weights*err))
    delta=np.insert(np.clip(u,-1,1)*caps*gain,3,0.)
    delta[0]=np.clip(delta[0],-q[0],0.) # S7 assure le rapprochement principal
    choice=q.copy()
    # Chercher aussi un pas qui dégage le passage de S7, sous réserve
    # de réduire l'erreur prédite sur les deux images combinées.
    D=np.diag([1.,1.2,8.,16.,5.])**2
    A=weights[:,None]*model
    dq=np.linalg.solve(A.T@A+D,-A.T@(weights*err)-D@np.delete(q,3))
    finish=np.insert(np.clip(dq,-caps,caps)*gain,3,0.)
    finish[0]=np.clip(finish[0],-q[0],0.)
    def merit(pos):
        x=np.delete(pos,3)
        return np.hypot(norm((err+model@np.delete(pos-q,3))*weights),np.sqrt(x@D@x))
    best=merit(q)
    for axis in ('finish',None,0,1,2,3,4):
        step=delta.copy()
        if axis=='finish':step=finish.copy()
        elif axis is not None:
            j=model[:,axis]*weights
            a=-float((err*weights)@j)/(j@j+1.)
            step[:]=0
            step[[0,1,2,4,5][axis]]=gain*np.clip(a,-caps[axis],caps[axis])
            step[0]=np.clip(step[0],-q[0],0)
        if norm(step)<.03:continue
        for frac in (1.,.45):
            pred=norm((err+model@np.delete(step*frac,3))*weights)
            if pred>best and frac==.45:continue
            p,k=limit(q,step*frac)
            if k>0 and path(q,p,r) and path(p,q,r):
                value=merit(p)
                if norm(err+model@np.delete(p-q,3))>=norm(err):continue
                if value<best:best=value;choice=p
                break
    return choice

# Six écarts transversaux, deux erreurs d'orientation. Toutes les longueurs
# sont en pixels sur le flux 960×540. Aucun appel au plan de fracture.
def point_error(offsets,angles):
    return np.r_[np.asarray(offsets).reshape(6)/np.sqrt(3.),.55*np.asarray(angles)]

def fine_pose(q,residual,rail,model,gain):
    from .learning import space
    if rail!=145 or not np.isfinite(residual).all():return q.copy()
    floor=next((a for a in (120,125,130,135,145) if space(q,a)),145)
    axes=[0,1,2,4,5]
    cap=np.array([min(.55,max(q[0],0)),1.5,.5,.25,.45])
    B=model*cap
    opts=[]
    # Recalculer sur les axes encore disponibles. La course axiale est
    # commune au rail et au plateau, les angles et Z sont couplés.
    for subset in ([0,1,2,3,4],[0,1,2],[1,2,4],[1,2,3],[1,2],[2,3],[0,1],[1,4]):
        M=B[:,subset]
        u=np.zeros(5)
        u[subset]=np.linalg.solve(M.T@M+.6*np.eye(len(subset)),-M.T@residual)
        opts.append(np.clip(u,-1,1))
    for j,col in enumerate(B.T):
        opts.append(np.eye(5)[j]*np.clip(-col@residual/(col@col+.5),-1,1))
    def cost(r):
        dist=np.hypot(r[:6],r[6:12])
        return norm(r)+.65*max(dist)
    best=cost(residual);target=q.copy()
    for opt in opts:
        opt[0]=min(0,opt[0]) if min(residual[6:12])>.5 else 0
        for f in (1.,.5,.25,.125):
            p=q.copy();p[axes]=np.round(q[axes]+opt*cap*f*gain,4)
            delta=p[axes]-q[axes]
            if np.max(abs(delta))<.025:break
            v=residual+model@delta
            score=cost(v)
            if score>=best or not space(p,floor):continue
            if any(norm(v[i:i+3])>norm(residual[i:i+3])+.35 for i in (0,3)):continue
            if path(q,p,rail) and path(p,q,rail) and path(p,np.zeros(6),180):
                best,target=score,p
    return target
