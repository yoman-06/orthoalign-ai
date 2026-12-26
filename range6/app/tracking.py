"""Suivi de deux fragments. Toutes les mesures sont extraites du flux 960 x 540."""
import cv2 as cv
import numpy as np
from . import analyse
from time import monotonic
class Lost(Exception):pass
def gray(im):return cv.cvtColor(im,cv.COLOR_BGR2GRAY)
def features(parts):
    return analyse.geometry(parts)
def vector(frames):
    # Projeter les erreurs angulaires à un bras de lecture de 100 pixels.
    m=np.array([f[2] for f in frames])
    return np.array([m[0,0]/2**.5,m[1,0]/2**.5,m[0,1],m[1,1],100*m[0,2],100*m[1,2]])
_flow=None
_gpu=None
backend='LK CPU'
def flow(g0,g1,points):
    global _flow,_gpu,backend
    if _gpu is None:
        import os
        _gpu=False
        if os.getenv('OA_CPU')!='1':
            try:
                cls=getattr(cv,'cuda_SparsePyrLKOpticalFlow',None) or getattr(cv.cuda,'SparsePyrLKOpticalFlow',None)
                if cls and cv.cuda.getCudaEnabledDeviceCount()>0:
                    _flow=cls.create((21,21),2,15,False)
                    _gpu=True
            except Exception:pass
    if _gpu:
        try:
            a,b,u=[cv.cuda_GpuMat() for _ in range(3)]
            a.upload(g0);b.upload(g1);u.upload(points.reshape(1,-1,2))
            v,s,e=_flow.calc(a,b,u,None)
            w,t,_=_flow.calc(b,a,v,None)
            result=(v.download().reshape(-1,2),w.download().reshape(-1,2),s.download().reshape(-1,1),t.download().reshape(-1,1),e.download().reshape(-1,1))
            if not all(len(q)==len(points) for q in result):raise ValueError('dimensions LK CUDA')
            backend='LK CUDA'
            return result
        except Exception as ex:
            print('Repli suivi CPU',ex);_gpu=False;backend='LK CPU'
    args=dict(winSize=(21,21),maxLevel=2,criteria=(3,15,.02))
    cur,s,err=cv.calcOpticalFlowPyrLK(g0,g1,points,None,**args)
    back,t,_=cv.calcOpticalFlowPyrLK(g1,g0,cur,None,**args)
    return cur,back,s,t,err

class Track:
    def __init__(self,im,parts):
        self.g=gray(im);self.original=[p[2].copy() for p in parts]
        self.T=np.array([np.eye(3),np.eye(3)])
        self.pts=self.corners(self.g,self.original)
    def corners(self,g,masks):
        result=[]
        for m in masks:
            x,y,w,h=cv.boundingRect(m)
            pad=5;x0=max(x-pad,0);y0=max(y-pad,0)
            region=np.s_[y0:y+h+pad,x0:x+w+pad]
            support=cv.dilate(m[region],np.ones((7,7),np.uint8))
            pts=cv.goodFeaturesToTrack(g[region],42,.008,5,mask=support,blockSize=5)
            if pts is None or len(pts)<4:raise Lost('Peu de détails sur le fragment')
            result.append(pts.reshape(-1,2)+np.float32([x0,y0]))
        return result
    def update(self,im):
        g=gray(im)
        prev=np.vstack(self.pts).astype('float32')
        cur,back,s,t,err=flow(self.g,g,prev)
        good=(s[:,0]>0)&(t[:,0]>0)&(err[:,0]<30)&(np.linalg.norm(back-prev,axis=1)<1.7)
        offset=0;nextT=[];items=[];masks=[]
        for i,points in enumerate(self.pts):
            r=slice(offset,offset+len(points));offset+=len(points)
            a,b=prev[r][good[r]],cur[r][good[r]]
            if len(a)<4 or np.ptp(a[:,0])<22:raise Lost('Points dispersés insuffisants')
            M,inliers=cv.estimateAffinePartial2D(a,b,method=cv.RANSAC,ransacReprojThreshold=2.2)
            if M is None or inliers.sum()<max(4,len(a)*.52):raise Lost('Suivi incohérent')
            scale=np.linalg.norm(M[:,0])
            if not .94<scale<1.06 or np.median(np.linalg.norm(b-a,axis=1))>38:raise Lost('Saut dans le flux')
            T=np.vstack((M,[0.,0.,1.]))@self.T[i]
            if not .79<np.linalg.norm(T[:2,0])<1.24:raise Lost('Dérive de taille')
            m=cv.warpAffine(self.original[i],T[:2],(960,540),flags=cv.INTER_NEAREST)
            x,y,w,h=cv.boundingRect(m)
            if w<35 or min(x,y,960-x-w,540-y-h)<2:raise Lost('Fragment hors cadre')
            masks.append(m);nextT.append(T)
            items.append((x+w/2,w,h,m,None))
        if items[0][0]>=items[1][0]:raise Lost('Ordre des fragments')
        out,msg,parts=analyse.draw(im,(0,*items),True)
        if parts is None:raise Lost(msg)
        self.pts=self.corners(g,masks);self.g=g;self.T=np.array(nextT)
        return out,'Suivi · '+msg,features(parts)

class Observer:
    def __init__(self,owner):
        self.d=owner;self.current=None;self.display=None;self.trackers=None
        self.reason='';self.last_yolo=0;self.freq=0
    def reset(self):
        self.trackers=None;self.current=None;self.display=None
    def post(self,frames,ts,source):
        q=vector(frames)
        if not np.isfinite(q).all():raise Lost('Mesure non finie')
        self.display=frames
        self.current=(ts,q,frames,source)
    def detect(self):
        self.reset()
        for attempt in range(2):
            pair=self.d.burst()
            found=[];seed=[]
            for name,f in zip(('TOP','SIDE'),pair):
                self.d.check()
                out,msg,p=analyse.run(f[1],{},f[1],name)
                found.append((out,'YOLO · '+msg,features(p) if p else None))
                if p:
                    try:seed.append(Track(f[1],p))
                    except Lost:pass
            self.display=found
            if all(x[2] is not None for x in found):
                self.last_yolo=monotonic()
                self.post(found,min(x[0] for x in pair),'YOLO')
                if len(seed)==2:self.trackers=seed
                return self.current
        raise Lost('Paire incomplète · recentrer les fragments')
    def run(self):
        n=0;start=monotonic()
        while not self.d.abort.wait(.008):
            group=self.trackers
            if not group:continue
            try:
                pair=self.d.data()
                frames=[tr.update(f[1]) for tr,f in zip(group,pair)]
                if self.trackers is group:
                    self.post(frames,min(x[0] for x in pair),'LK')
                    n+=1
                    if monotonic()-start>=1:
                        self.freq=round(n/(monotonic()-start),1);start=monotonic();n=0
            except Exception as exc:
                if self.trackers is group:
                    self.reason=str(exc);self.reset();self.freq=0
    def sample(self,force=False):
        if force or not self.trackers or monotonic()-self.last_yolo>16:
            shot=self.detect()
            if not self.trackers:return shot
        start=last=monotonic();seq=[]
        while monotonic()-start<1.3 and self.trackers:
            self.d.check()
            row=self.current
            if row and row[0]>last:
                seq.append(row);last=row[0]
                if len(seq)==4:
                    med=np.median([s[1] for s in seq],axis=0)
                    frames=[]
                    for i,(im,msg,_) in enumerate(row[2]):
                        values=np.stack([sample[2][i][2] for sample in seq])
                        a=np.median(values,axis=0)
                        a[3:6]=values[:,3:6].min(axis=0)
                        # Le minimum sert au dégagement, jamais à certifier la précision.
                        worst=np.hypot(values[:,3:6],values[:,9:12]).max(axis=0)
                        frames.append((im,msg,np.r_[a,worst]))
                    return last,med,frames,'LK médiane'
            import time
            time.sleep(.015)
        return self.detect()
