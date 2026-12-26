from pathlib import Path
import numpy as np
import cv2 as cv
import zipfile,shutil
ROOT=Path(__file__).resolve().parents[1]/'models'
nets={}
from . import accelerate
def predict(t,im):
    return decode(t,accelerate.infer(ROOT/t/'best.onnx',im,nets,t))

def decode(t,out):
    seg=t=='seg';n=3 if seg else 2
    y=out[0][0].T
    if y.shape[1]!=(39 if seg else 27) or len(out)!=(2 if seg else 1):raise ValueError(t+' : sorties ONNX incompatibles')
    if not all(np.isfinite(a).all() for a in out):raise ValueError('Sortie non finie')
    y=y[y[:,4:4+n].max(1)>.18]
    if not len(y):return []
    boxes=y[:,:4].copy();boxes[:,:2]-=boxes[:,2:]/2
    scores=y[:,4:4+n].max(1)
    ids=cv.dnn.NMSBoxes(boxes.tolist(),scores.tolist(),.18,.5)
    parts=[]
    for k in np.asarray(ids).flatten()[:20]:
        r=y[k];x,b,w,h=boxes[k]
        l,u=np.floor([x/.8,(b-168)/.8]).astype(int).clip(0,[960,540])
        a,d=np.ceil([(x+w)/.8,(b+h-168)/.8]).astype(int).clip(0,[960,540])
        if a<=l or d<=u:continue
        p=dict(cls=int(r[4:4+n].argmax()),conf=float(scores[k]),box=[int(e) for e in (l,u,a,d)])
        if seg:
            logits=np.einsum('i,ijk->jk',r[7:],out[1][0])
            m=np.zeros((540,960),np.uint8)
            m[u:d,l:a]=accelerate.resize(accelerate.resize(logits,(768,768))[168:600],(960,540))[u:d,l:a]>0
            p['mask']=m
        else:p['kp']=(r[6:].reshape(7,3)-[0,168,0])/[.8,.8,1]
        parts.append(p)
    return parts

def overlap(a,b):
    x,y,r,s=a;l,u,h,k=b
    t=max(0,min(r,h)-max(x,l))*max(0,min(s,k)-max(y,u))
    return t/max(1,(r-x)*(s-y)+(h-l)*(k-u)-t)
def prepare(im,profile):
    if profile=='normal':return im
    if profile in ('fond','fond_gris'):
        # Atténuation progressive du décor, géométrie des pixels inchangée.
        y=np.arange(im.shape[0])[:,None,None]
        alpha=np.clip((220-np.abs(y-270))/80,0,1)
        dst=(im*alpha+119*(1-alpha)).astype(np.uint8)
        return prepare(dst,'gris') if profile=='fond_gris' else dst
    if profile=='gris':return cv.cvtColor(cv.cvtColor(im,cv.COLOR_BGR2GRAY),cv.COLOR_GRAY2BGR)
    if profile=='contraste':
        a=cv.cvtColor(im,cv.COLOR_BGR2LAB)
        a[:,:,0]=cv.createCLAHE(clipLimit=1.8,tileGridSize=(8,8)).apply(a[:,:,0])
        return cv.cvtColor(a,cv.COLOR_LAB2BGR)
    raise ValueError('Profil inconnu')
