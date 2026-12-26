"""Observation transversale à l'arrêt. Aucune sortie vers l'actionneur."""
import numpy as np,cv2 as cv
from . import vision
from itertools import combinations
from math import atan2,degrees

_last={}
def candidates(im,center,raw,view):
    # plusieurs fenêtres 16:9, retour en coordonnées image communes
    best=None
    single=None
    trials=[(1.,'normal'),(.8,'normal'),(.7,'gris'),(.7,'normal'),(.6,'flip'),(.7,'contraste')]
    if view=='SIDE':trials=[(.7,'normal'),(.8,'normal'),(.6,'flip'),(1.,'normal'),(.7,'gris'),(.7,'contraste')]
    if view in _last:trials=[_last[view]]+[p for p in trials if p!=_last[view]]
    if view=='SIDE':trials.extend([(.52,'normal',115),(.65,'normal',55),(.72,'contraste',-42),(.80,'flip',32),(.60,'gris',-25)])
    pool=[]
    for trial in dict.fromkeys(trials):
        frac,mode=trial[:2]
        origin=(center[0]+(trial[2] if len(trial)>2 else 0),center[1])
        w,h=int(960*frac),int(540*frac)
        x,y=[int(np.clip(c-d//2,0,n-d)) for c,d,n in zip(origin,(w,h),(960,540))]
        H,W=raw.shape[:2]
        crop=raw[round(y*H/540):round((y+h)*H/540),round(x*W/960):round((x+w)*W/960)]
        if mode=='flip':crop=cv.flip(crop,1)
        if mode in ('contraste','gris'):crop=vision.prepare(crop,mode)
        a=[]
        detections=vision.predict('seg',crop)
        print(view,'ROI',frac,mode,'SEG',[(p['cls'],round(p['conf'],3)) for p in detections])
        for p in detections:
            if mode=='flip':p['mask']=cv.flip(p['mask'],1)
            m=np.zeros((540,960),np.uint8)
            m[y:y+h,x:x+w]=vision.accelerate.resize(p['mask'],(w,h),interpolation=cv.INTER_NEAREST)
            comp=cv.connectedComponentsWithStats(m)
            if comp[0]<2:continue
            k=1+comp[2][1:,4].argmax()
            u,v,b,d,area=comp[2][k]
            if b<35 or b<1.25*d or area<300 or area<.37*b*d:continue
            if min(u-x,v-y,x+w-u-b,y+h-v-d)<2:continue
            if abs(v+d/2-270)>120 or abs(u+b/2-480)>255:continue
            a.append((u+b/2,b,d,(comp[1]==k).astype('uint8'),p))
            if single is None or p['conf']>single[4]['conf']:single=a[-1]
        pool.extend(a)
        for l,r in combinations(sorted(pool,key=lambda z:z[0]),2):
            if not l[0]<center[0]<r[0]:continue
            if abs(cv.boundingRect(l[3])[1]-cv.boundingRect(r[3])[1])>130:continue
            if r[0]-l[0]<.41*(l[1]+r[1]) or min(l[1],r[1])<.5*max(l[1],r[1]):continue
            if np.count_nonzero(l[3]&r[3])>.05*min(l[3].sum(),r[3].sum()):continue
            score=min(l[4]['conf'],r[4]['conf'])+.2*max(l[4]['conf'],r[4]['conf'])
            if best is None or score>best[0]:
                if draw(im,(score,l,r),False)[2] is not None:best=(score,l,r)
        if best:
            _last[view]=trial
            break
    return best,single

def pt(a):return tuple(np.rint(a).astype(int).tolist())
def run(im,config=None,raw=None,view="TOP"):
    config=config or {}
    out=im.copy();center=config.get('center',[480,270])
    best,single=candidates(im,center,im if raw is None else raw,view)
    if not best and single is not None:
        m=single[3]>0
        out[m]=out[m]*.5+np.array([15,165,255])*.5
        return out,"Masque partiel · pas de mesure · recentrer entre les fragments",None
    if not best:return out,'Paire absente · vérifier le cadrage',None
    return draw(im,best,False)

def draw(im,best,tracked):
    out=im.copy()
    features=Parts();labels=[];faces=[]
    gray=cv.GaussianBlur(cv.cvtColor(im,cv.COLOR_BGR2GRAY),(5,5),1)
    gradX=np.abs(cv.Sobel(gray,cv.CV_32F,1,0))
    grad=np.abs(cv.Sobel(gray,cv.CV_32F,0,1))
    for i,(_,b,d,m,p) in enumerate(best[1:]):
        if not tracked:m=refine(im,m)
        c=[(113,231,116),(255,185,64)][i]
        out[m>0]=out[m>0]*.65+np.array(c)*.35
        ys,xs=np.where(m);lo,hi=xs.min(),xs.max()
        rows=[]
        for x in np.linspace(lo+.15*b,hi-.15*b,32).astype(int):
            y=np.flatnonzero(m[:,x])
            if len(y)>4: rows.append((x,y[0],y[-1]))
        if len(rows)<12:return out,'Contours incomplets',None
        u,top,bot=np.array(rows).T
        # Affiner les bords haut et bas à proximité du masque.
        for edge in (top,bot):
            for k,x in enumerate(u):
                y=edge[k];loY=max(0,y-5);hiY=min(540,y+6)
                g=grad[loY:hiY,x]
                if len(g) and g.max()>18:edge[k]=loY+g.argmax()
        # Ajuster les deux droites indépendamment, puis estimer la coupe
        # par la médiane des intersections sur la largeur utile du masque.
        def fit(edge):
            vx,vy,_,_=cv.fitLine(np.column_stack((u,edge)).astype('f'),cv.DIST_HUBER,0,.01,.01).ravel()
            s=float(vy)/max(float(vx),1e-5)
            return s,float(np.median(edge-s*u))
        st,bt=fit(top);sb,bb=fit(bot)
        slope=.5*(st+sb);mid=.5*(bt+bb)
        if max(abs(st),abs(sb))>.65 or abs(st-sb)>.22:return out,'Bords incohérents',None
        def xy(x):return np.array([x,mid+slope*x])
        def edgepoint(x,upper):
            return np.array([x,(st*x+bt) if upper else (sb*x+bb)])
        ref=hi if not i else lo
        h=(sb-st)*ref+bb-bt
        if h<7:return out,'Épaisseur insuffisante',None
        cut=[]
        for y in np.linspace(mid+slope*ref-.31*h,mid+slope*ref+.31*h,17).round().astype(int):
            if not 1<=y<539:continue
            col=np.flatnonzero(m[y])
            if len(col)<.28*(hi-lo):continue
            tip=int(col[0] if i else col[-1])
            if abs(tip-ref)>max(10,.17*(hi-lo)):continue
            l=max(1,tip-5);r=min(959,tip+6)
            line=gradX[y,l:r]
            if len(line) and line.max()>20:
                tip=.35*tip+.65*(l+line.argmax())
            cut.append((y,tip))
        if len(cut)<7:return out,'Face de coupe incomplète',None
        yy,xx=np.asarray(cut).T
        ex=float(np.median(xx))
        if np.median(abs(xx-ex))>max(4,.18*h):return out,'Extrémité instable',None
        end=xy(ex)
        # Orientation locale de la face, régularisée par la normale à l'axe.
        vy,vx,_,_=cv.fitLine(np.column_stack((yy,xx)).astype('f'),cv.DIST_HUBER,0,.01,.01).ravel()
        k=-slope
        if abs(vy)>.8 and np.ptp(yy)>6:
            k+=.65*float(np.clip(vx/vy+slope,-.23,.23))
        ex=float(np.median(xx-k*(yy-end[1])))
        end=xy(ex)
        corners=[]
        for upper in (True,False):
            a0,s0=(bt,st) if upper else (bb,sb)
            xp=(ex-k*(end[1]-a0))/(1-k*s0)
            c1=edgepoint(xp,upper)
            corners.append(c1)
            cv.line(out,pt(edgepoint(lo if not i else hi,upper)),pt(c1),(240,230,40),2,cv.LINE_AA)
        cv.line(out,pt(xy(lo if not i else hi)),pt(end),(25,40,245),2,cv.LINE_AA)
        cv.line(out,pt(corners[0]),pt(corners[1]),(20,190,240),1,cv.LINE_AA)
        faces.append(np.array([corners[0],end,corners[1]]))
        lbl='T0%d'%(i+1)
        cv.putText(out,lbl,pt(xy(lo)+[0,-d*.65-7]),cv.FONT_HERSHEY_SIMPLEX,.49,c,1,cv.LINE_AA)
        labels.append(lbl)
        features.append((end,slope,m))
    a,b=faces
    gaps=b[:,0]-a[:,0]
    if min(gaps)<-2:return out,'Bords superposés · revoir les vues',None
    for p0,p1 in zip(a,b):
        for t0 in np.arange(0,1,8/max(8,norm2(p1-p0))):
            dt=4/max(8,norm2(p1-p0))
            cv.line(out,pt(p0+t0*(p1-p0)),pt(p0+min(1,t0+dt)*(p1-p0)),(240,240,240),1,cv.LINE_AA)
        for q in (p0,p1):
            cv.circle(out,pt(q),5,(30,30,30),-1,cv.LINE_AA)
            cv.circle(out,pt(q),3,(0,240,255),-1,cv.LINE_AA)
    features.faces=faces
    g,dy,ang,*_=geometry(features)
    msg=f'X haut / centre / bas {gaps[0]:.1f} / {gaps[1]:.1f} / {gaps[2]:.1f} px · Δ {dy:+.1f} px · {degrees(ang):+.2f}°'
    return out,msg,features

class Parts(list):
    pass
norm2=np.linalg.norm
def geometry(parts):
    (a,s,_),(b,t,_)=parts
    A,B=parts.faces
    x=(a[0]+b[0])/2
    dy=B[:,1]+t*(x-B[:,0])-A[:,1]-s*(x-A[:,0])
    gaps=B[:,0]-A[:,0]
    return np.array([np.median(gaps),np.median(dy),np.arctan(t)-np.arctan(s),*gaps,*dy,*(B[:,1]-A[:,1])])
def refine(im,m):
    # Apprendre la teinte réelle dans le coeur de chaque masque.
    x,y,w,h=cv.boundingRect(m)
    a=m[y:y+h,x:x+w]
    bgr=im[y:y+h,x:x+w]
    lab=cv.cvtColor(bgr,cv.COLOR_BGR2LAB).astype(np.int16)
    hsv=cv.cvtColor(bgr,cv.COLOR_BGR2HSV)
    seed=cv.erode(a,np.ones((7,7),np.uint8),borderValue=0)>0
    if seed.sum()<100:return m
    center=np.median(lab[seed],axis=0)
    hh,ss,vv=cv.split(hsv)
    keep=(np.abs(lab-center)<[54,16,19]).all(2)&(vv>48)&~((hh>33)&(hh<90)&(ss>65))
    b=cv.morphologyEx(a&keep.astype('uint8'),cv.MORPH_CLOSE,np.ones((3,3),np.uint8))&a
    n,labels,stats,_=cv.connectedComponentsWithStats(b)
    if n<2:return m
    k=1+stats[1:,4].argmax()
    if stats[k,4]<.78*a.sum() or stats[k,2]<.90*w:return m
    out=np.zeros_like(m);out[y:y+h,x:x+w]=labels==k
    return out
