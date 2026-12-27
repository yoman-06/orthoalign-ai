from .learning import pwm6
"""OrthoAlign Live S7, essai progressif sur maquette P09."""
from .learning import AUTO,safe,Z
from .plan import PLAN
from .tracking import Observer,Lost
from .search import propose,norm,J,point_error,fine_pose
from .learning import path,space
from zipfile import ZipFile
import json,time,threading,random,shutil
import numpy as np
import cv2 as cv
from . import tracking,vision
from .banc import Station,ROOT,log,now,require
from .control import Z,single,valid
class Demo(Station):
    def __init__(self,cams):
        super().__init__(cams)
        self.znote="";self.slope=None;self.worst=None;self.tips=None;self.offsets=None
        self.lock=threading.RLock()
        self.phase='OFF';self.near=120;self.rail=None;self.ready=self.reverse=self.verified=False
        self.gen=self.i=self.pose_time=0
        self.ticks=self.obs=self.base=self.park=self.scenario=self.target=None
        self.features=[];self.action='';self.pct=30;self.order=[]
        self.note='Vérifier la zone et la position initiale du rail'
        self.run=ROOT/'logs'/str(time.time_ns())
        self.run.mkdir(parents=True)
        self.eye=Observer(self);self.summary='';self.response={};self.results=[]
        self.nearImage=None;self.folder='';self.curve=[];self.pause=threading.Event()
    def init_models(self):
        try:
            vision.accelerate.setup(vision.ROOT/"seg"/"best.onnx")
            vision.predict('seg',np.zeros((540,960,3),np.uint8));self.ready=True
        except Exception as e:self.set(str(e))
    def guard(self):
        while not self.abort.wait(.45):
            if self.armed:
                try:
                    self.check()
                    if self.busy.acquire(False):
                        try:self.query('id','OA6 ACTIVE')
                        finally:self.busy.release()
                except Exception as ex:self.stop(str(ex))
    def stop(self,reason='STOP'):
        self.gen+=1;super().stop();self.note=reason+' · arrêt verrouillé, couple possible'
    def query(self,cmd,expected):
        self.write(cmd);start=ping=now()
        while now()-start<2:
            self.check()
            if now()-ping>.18:self.write('ping');ping=now()
            s=self.port.readline().decode().strip()
            if not s:continue
            require(s==expected or (expected=='PWM' and s.startswith('PWM ')),s)
            return s
        raise ValueError('Réponse absente '+cmd)
    def slide(self,d):
        require((d>=self.rail or space(self.q,d)) and self.near<=d<=180,'S7 hors zone')
        while self.rail!=d:
            inc=1 if self.rail-self.near<10 else 5
            goal=int(self.rail+np.clip(d-self.rail,-inc,inc))
            self.query('rail '+str(goal),'RAIL '+str(goal));self.rail=goal;self.pose_time=time.time_ns()
            if self.ticks:self.ticks=self.ticks[:6]+[int(np.clip(round((500+1900*goal/180)*4096/20000),211,491))]
            self.publish()
        self.publish();time.sleep(.32)
    def data(self):
        self.check();pair=self.c.snapshot()
        require(all(x[3].shape[:2]==self.c.mode[1::-1] for x in pair),'Mode caméra différent de la sélection')
        return pair[::-1] if self.reverse else pair
    def burst(self):
        # Une seule inférence par vue sur cinq images filtrées.
        pairs=[self.data() for _ in range(5)]
        out=[]
        for frames in zip(*pairs):
            f=frames[-1]
            a=np.stack([x[1] for x in frames])
            im=np.partition(a,2,axis=0)[2].copy()
            out.append((f[0],im,f[2],f[3]))
        return out
    def closeable(self):
        return self.q[0]>=0 and np.all(abs(self.q)<=[.4,.35,.3,.45,.15,.15])
    def clear(self):
        self.obs=None;self.features=[]
    def save(self,name,obj):
        path=self.run/name
        path.parent.mkdir(exist_ok=True,parents=True)
        path.write_text(json.dumps(obj,ensure_ascii=False,indent=2,allow_nan=False))
    def pack(self):
        tmp=self.run/'temp.part'
        with ZipFile(tmp,'w') as z:
            for p in self.run.rglob('*'):
                if p.is_file() and p.suffix in ('.json','.jpg','.png'):
                    z.write(p,p.relative_to(self.run))
        tmp.replace(self.run/'results.zip')
    def waitPause(self):
        self.check()
        if self.pause.is_set():
            previous=self.note;self.set('Pause entre mouvements · reprendre ou STOP')
            while self.pause.is_set():
                self.check();time.sleep(.08)
            self.set(previous)
    def move(self,q):
        self.waitPause()
        require(path(self.q,q,self.rail),'Trajectoire non disponible')
        if not np.allclose(q,self.q,atol=.00005):self.send(q)
        require(np.max(abs(q-self.q))<.001,'Cible limitée par ESP32 · vérifier le banc')
    def measure(self,label,force=False):
        self.check()
        ts,x,views,method=self.eye.sample(force)
        self.check()
        folder=self.run/self.folder/label
        folder.mkdir(parents=True,exist_ok=True)
        for name,view in zip(['TOP','SIDE'],views):
            require(cv.imwrite(str(folder/(name+'.jpg')),view[0]),'Image non enregistrée')
        e=x-self.ref_vector() if self.base is not None else np.zeros(6)
        self.tips=np.array([v[2][3:6] for v in views])
        if self.tips.shape!=(2,3) or not np.isfinite(self.tips).all():raise Lost('Écarts incomplets')
        self.offsets=np.array([v[2][9:12] for v in views])
        self.worst=np.array([v[2][12:15] for v in views]) if method=='LK médiane' else np.hypot(self.tips,self.offsets)
        if self.offsets.shape!=(2,3) or not np.isfinite(self.offsets).all():raise Lost('Points incomplets')
        self.save(folder/'mesure.json',dict(bords_px=self.tips.tolist(),dy_points_px=self.offsets.tolist(),decalages_px=[v[2][6:9].tolist() for v in views],source=method,t=ts,q=None if self.q is None else self.q.tolist(),pwm=self.ticks,rail=self.rail,s=x.tolist(),erreur=e.tolist(),norme=norm(e)))
        if self.base is None:return x
        self.curve=(self.curve+[round(self.display_error(x),2)])[-36:]
        return e
    def readZ(self,label):
        try:
            time.sleep(.25)
            self.measure('Ztest/'+label,True)
            return float(np.median(self.offsets[1]))
        except Lost as ex:
            log('Z SIDE indisponible '+str(ex))
            return None
    def testZ(self,q):
        a=self.readZ('home')
        self.move(q)
        b=self.readZ('haut')
        self.move(Z)
        c=self.readZ('retour')
        self.slope=None
        if None not in (a,b,c):
            v=b-(a+c)/2
            if abs(a-c)<=2 and abs(v)>max(2,2*abs(a-c)):
                self.slope=float(v/q[2])
        self.znote='Test Z à 180° · SIDE '+ ' / '.join('?' if x is None else '%+.1f'%x for x in (a,b,c))+' px (HOME / +%.2f / HOME)'%q[2]
        self.znote+=' · réponse non confirmée' if self.slope is None else ' · %+.2f px/mm commandé'%self.slope
        log(self.znote)
        self.save('Ztest/diagnostic.json',dict(side=[a,b,c],z=float(q[2]),slope=self.slope))
    def roomZ(self,sign):
        lo,hi=0,5500
        p=self.q.copy()
        while lo<hi:
            mid=(lo+hi+1)//2
            p[2]=round(self.q[2]+sign*mid/10000,4)
            if space(p,120):lo=mid
            else:hi=mid-1
        p[2]=round(self.q[2]+sign*lo/10000,4)
        return lo/10000,pwm6(p)!=pwm6(self.q)
    def finishZ(self,reason):
        if self.rail!=120 or self.slope is None or reason in ('bord proche','Avance S7 non confirmée','points superposés'):return reason
        for k in range(3):
            self.waitPause()
            self.measure('Zfin%d_avant'%k,True)
            dy=self.offsets[1].copy()
            if min(abs(dy))<=2 or np.any(dy*dy[1]<=0):break
            sign=-1 if dy[1]*self.slope>0 else 1
            room,changed=self.roomZ(sign)
            if not changed or room==0:break
            q=self.q.copy()
            step=min(.25,room,float(abs(np.median(dy)/self.slope))*.5)
            p=q.copy();p[2]=round(q[2]+sign*step,4)
            if self.tips.min()<=2 or np.min(self.tips+np.sqrt(2)*J[:2,2,None]*(p[2]-q[2]))<=2:break
            if pwm6(p)==pwm6(q) or not(path(q,p,120) and path(p,q,120) and path(p,Z,180)):break
            self.set('Finition Z seule · %+.4f mm · X conservé'%(p[2]-q[2]))
            self.move(p)
            self.measure('Zfin%d_apres'%k,True)
            if self.tips.min()<=2:return 'bord proche'
            if norm(self.offsets[1])>=norm(dy)-.3:
                self.move(q)
                self.measure('Zfin%d_retour'%k,True)
                return 'Z · gain non confirmé'
            reason='finition Z'
        return reason
    def initial(self):
        require(len(PLAN)>10 and all(safe(Z,q) and safe(q,Z) for q in AUTO),'Plan incompatible')
        self.eye.reset();self.data();self.open();self.query('range6','RANGE6 120');self.query('limit 120','LIMIT 120')
        self.rail=180;self.send(Z,True)
        for name,q in zip(['X','Y','Z','Lacet','Tangage','Roulis'],AUTO):
            self.set('Autotest · '+name)
            if name=='Z':self.testZ(q)
            else:self.move(q);self.move(Z)
        self.set('S7 · acquisition proche à 120°')
        self.slide(120)
        try:
            self.nearImage=self.measure('proche',True)
            self.znote+=' · HOME à 120° SIDE %+.1f px'%np.median(self.offsets[1])
            log(self.znote)
        except Lost:self.nearImage=None
        self.set('S7 · retrait à 180°')
        self.slide(180)
        self.set('Confirmer le retrait physique de S7 et la référence HOME avant Fracture')
        return 'READY'
    def home(self):
        self.eye.reset()
        self.set('Retrait S7 puis HOME')
        if self.rail!=180 or (self.base is not None and self.i>0):
            self.slide(180)
            if self.base is not None:
                v=self.measure('retrait',True)+self.ref_vector()
                if np.any(v[:2]<self.nearImage[:2]+.35*(self.base[:2]-self.nearImage[:2])):raise Lost('Retrait S7 non confirmé')
        self.move(Z)
        self.base=None;self.curve=[];self.summary='';self.folder=''
        self.set('HOME · vérifier le retrait S7')
        return 'READY'
    def simulate(self):
        if self.i and self.base is not None:self.home()
        self.base=None;self.curve=[];self.summary=''
        self.folder='prise_%03d'%(self.i+1)
        self.set('Mesure de référence à 180°')
        self.base=self.measure('reference',True)
        if self.nearImage is None or not self.consistent():
            self.set('Références à refaire · S7 à 120° puis retrait')
            self.base=None;self.slide(120)
            try:
                self.nearImage=self.measure('proche',True)
                self.znote+=' · HOME à 120° SIDE %+.1f px'%np.median(self.offsets[1])
                log(self.znote)
            finally:
                if not self.abort.is_set():self.slide(180)
            self.base=self.measure('reference',True)
        if not self.consistent():
            self.base=None
            raise Lost('Course S7 non visible sur les deux vues')
        if not self.order:
            self.order=list(range(len(PLAN)));random.SystemRandom().shuffle(self.order)
            if self.order[-1]==self.scenario:self.order.reverse()
        self.scenario=self.order.pop();self.i+=1
        self.set('Fracture · déplacement de T02')
        self.eye.reset();self.move(PLAN[self.scenario])
        self.set('Fracture en place · Start pour analyser et corriger')
        return 'OUT'
    def consistent(self):
        return self.nearImage is not None and np.all(self.base[:2]-self.nearImage[:2]>5) and np.all(self.nearImage[:2]>0)
    def ref_vector(self,angle=None):
        # Interpolation de la table S7 aller mesurée, en mm à HOME.
        g=np.interp(self.rail if angle is None else angle,range(120,181,5),[3,5,6,8,9,10,11,13,15,16,17,18,20])
        return self.nearImage+(self.base-self.nearImage)*(g-3)/17
    def paired(self):
        return bool(self.tips is not None and self.offsets is not None and
                    self.tips.shape==self.offsets.shape==(2,3) and
                    np.all(self.tips>=0) and self.worst is not None and self.worst.shape==(2,3) and np.all(self.worst<=2) and np.all(np.hypot(self.tips,self.offsets)<=2.0))
    def display_error(self,x):
        v=x.copy()
        v[:2]-=self.nearImage[:2]
        return norm(v)
    def correct5(self,obs):
        # Réponse 6 mesures x 5 axes. Le rail ne bouge plus. La cible
        # axiale correspond à la référence mesurée, le décalage latéral à zéro.
        axes=[0,1,2,4,5]
        cap=np.array([1.2,1.2,.55,.22,.6])
        gain=1.
        def expand(v):
            return np.r_[np.repeat(v[:2]*np.sqrt(2),3),np.repeat(v[2:4],3),v[4:]*1.7]
        def residual(v):
            dx=self.tips-self.nearImage[:2,None]*np.sqrt(2)
            return np.r_[dx.ravel(),self.offsets.ravel(),v[4:]*1.7]
        def cost(v):
            return norm(v)+.45*max(np.hypot(v[:6],v[6:12]))
        M=np.column_stack([expand(j) for j in J.T])
        for i in range(14):
            self.check()
            if self.pause.is_set():
                self.waitPause();obs=self.measure('pause5_'+str(i),True)+self.ref_vector()
            if self.paired():return 'points superposés'
            if self.tips.min()<=2:return 'bord proche'
            require(self.rail==120,'Rail non positionné')
            q=self.q.copy();ref=pwm6(q)
            require(ref is not None,'Pose PWM inconnue')
            r=residual(obs)
            A=M*cap
            options=[]
            for idx in ([0,1,2,3,4],[1,2,3,4],[0,1,2],[3,4],[1,2],[0],[1],[2],[3],[4]):
                B=A[:,idx];v=np.zeros(5)
                v[idx]=np.linalg.solve(B.T@B+.45*np.eye(len(idx)),-B.T@r)
                v[0]=np.clip(v[0],-q[0]/cap[0],0.)
                options.append(v*gain/max(norm(v),1))
            candidates=[]
            for v in options:
                for f in (1.,.9,.8,.7,.6,.5,.4,.3,.2,.15,.1,.06):
                    p=q.copy();p[axes]=np.round(q[axes]+cap*v*f,4)
                    if not space(p,120):continue
                    pred=M@(p-q)[axes]
                    if np.min(self.tips.ravel()+pred[:6])<=2:continue
                    value=cost(r+pred)
                    if value>=cost(r)-.08:continue
                    ticks=pwm6(p)
                    if ticks is not None and ticks!=ref:candidates.append((value,p))
            for _,p in sorted(candidates,key=lambda c:c[0]):
                if path(q,p,120) and path(p,q,120) and path(p,Z,180):break
            else:return 'aucun pas utile dans la course disponible'
            delta=(p-q)[axes]
            self.set('S7 120° · Δ X %+.2f Y %+.2f Z %+.2f mm · Pitch %+.2f Yaw %+.2f°'%tuple(delta))
            self.move(p)
            for retry in range(2):
                obs=self.measure('pas5_%02d_%d'%(i,retry),bool(retry))+self.ref_vector()
                if self.tips.min()<=2:return 'bord proche'
                new=residual(obs)
                if cost(new)<cost(r)-.12:break
            else:
                self.move(q)
                obs=self.measure('retour5_'+str(i),True)+self.ref_vector()
                if gain<.7:return 'gain non confirmé'
                gain=.5
                continue
            # Adapter localement le modèle sans changer la calibration persistante.
            M+=.18*np.outer(np.clip(new-r-M@delta,-2,2),delta)/(.5+delta@delta)
        return 'fin des pas'
    def sequence(self):
        if self.rail!=180:raise Lost('Revenir au HOME avant une nouvelle prise')
        self.set('Contrôle avant approche S7')
        first=self.measure('fracture',True)+self.ref_vector()
        start=self.display_error(first)
        for angle in (160,145,135,130,125,123,122,121,120):
            self.waitPause()
            if not space(self.q,angle):return start,'Marge mécanique S7'
            travel=(self.ref_vector()[:2]-self.ref_vector(angle)[:2])*np.sqrt(2)
            if np.any(self.tips.min(axis=1)<=travel+2):
                self.measure('controle_avant_'+str(angle),True)
                if np.any(self.tips.min(axis=1)<=travel+2):return start,'Bord proche avant %d°'%angle
            self.set('Approche S7 · %d°'%angle)
            self.slide(angle)
            obs=self.measure('rail_'+str(angle),angle in (160,145,120))+self.ref_vector()
            if angle in (160,145,120):
                moved=first[:2]-obs[:2]
                expected=self.base[:2]-self.ref_vector()[:2]
                if np.any(moved<np.maximum(1.,.45*expected)):return start,'Avance S7 non confirmée'
        return start,self.finishZ(self.correct5(obs))
    def series(self):
        self.summary=''
        try:
            start,reason=self.sequence()
            final=self.measure('bilan',True)+self.ref_vector()
            state='PARTIAL' if self.rail==120 and reason!='Avance S7 non confirmée' else 'HALT'
            if self.rail==120 and self.paired() and reason!='Avance S7 non confirmée':
                final=self.measure('confirmation',True)+self.ref_vector()
                if self.paired():
                    state='FIN';reason='6 paires confirmées à 2 px près'
        except Lost as exc:
            self.set('Mesure interrompue · '+str(exc)+' · vérifier avant Home')
            self.pack()
            return 'RETRAIT'
        score=self.display_error(final)
        detail=''
        if self.offsets is not None:
            rms=np.sqrt(np.mean(self.offsets**2,axis=1))
            detail=' · Points TOP %.1f / SIDE %.1f px RMS'%tuple(rms)
            self.save('dernier_alignement.json',dict(etat=state,max_px=self.worst.tolist(),distance_px=np.hypot(self.tips,self.offsets).tolist(),prise=self.i,rail=self.rail,dy_px=self.offsets.tolist(),x_px=self.tips.tolist(),rms_px=rms.tolist()))
            if state!='FIN':detail+=' · écart résiduel'
            self.save(self.run/self.folder/'controle_final.json',dict(etat=state,dy_px=self.offsets.tolist(),dx_px=self.tips.tolist(),q=self.q.tolist(),pwm=self.ticks,motif=reason))

        self.results.append(dict(etat=state,prise=self.i,scenario=self.scenario,initial=start,final=score,rail=self.rail,pose=self.q.tolist(),motif=reason))
        self.save('serie.json',self.results);self.pack()
        self.summary='%.1f → %.1f px équiv. · S7 %d° · %s'%(start,score,self.rail,reason)
        self.summary+=detail
        self.set(dict(FIN='Alignement confirmé',PARTIAL='Cycle terminé',HALT='Approche interrompue')[state]+' · S7 %d° · '%self.rail+reason+detail)
        return state
    def jog(self,cmd,phase):
        _,axis,sign,mode=cmd.split('/')
        j=['X','Y','Z','Roll','Pitch','Yaw'].index(axis)
        unit='mm' if j<3 else '°'
        delta=(1 if sign=='+' else -1)*([.5,.5,.25,0,.1,.25] if mode=='normal' else [.1,.1,.1,0,.05,.1])[j]
        key='manuel_'+str(time.time_ns())
        q=self.q.copy()
        event=dict(prise=self.i,rail=self.rail,axe=axis,demande=delta,unite=unit,avant=q.tolist(),pwm_avant=list(self.ticks))
        def record(stage):
            event['etat']=stage
            self.save(self.run/self.folder/key/'pas.json',event)
            log('JOG '+json.dumps(event,ensure_ascii=False))
        def sample(label):
            self.measure(key+'/'+label,True)
            event[label]=dict(dx=self.tips.tolist(),dy=self.offsets.tolist())
        record('demande')
        try:
            sample('px_avant')
            reason='limite de course ou trajectoire'
            fractions=[k/20 for k in range(20,0,-1)]
            if axis=='Z':
                room,_=self.roomZ(1 if delta>0 else -1)
                if 0<room<abs(delta):fractions=sorted(fractions+[room/abs(delta)],reverse=True)
            for f in fractions:
                target=q.copy();target[j]=round(q[j]+delta*f,4)
                if not space(target,120):continue
                if pwm6(target)==pwm6(q):
                    reason='PWM identique pour le pas disponible';continue
                gap=self.tips+((J[:2]@(target-q)[[0,1,2,4,5]])*np.sqrt(2))[:,None]
                if self.tips.min()<=2 or gap.min()<=2:
                    reason='bord proche sur une vue';continue
                if path(q,target,120) and path(target,q,120) and path(target,Z,180):break
            else:
                if axis=='Z':
                    room,change=self.roomZ(1 if delta>0 else -1)
                    event.update(marge_Z_mm=room,pwm_possible=change)
                    if not change:reason='course Z restante %.4f mm · PWM inchangé'%room
                event.update(motif=reason,applique=0)
                record('refus');self.set('Pas non envoyé · '+reason);self.pack()
                return phase
            event.update(cible=target.tolist())
            record('envoi')
            self.move(target)
            event.update(applique=round(float(self.q[j]-q[j]),4),apres=self.q.tolist(),pwm_apres=list(self.ticks))
            record('DONE')
            sample('px_apres')
            state='PARTIAL'
            if self.paired():
                sample('confirmation')
                if self.paired():state='FIN'
            record(state)
            self.summary='Manuel %s %+.4f / demandé %+.4f %s · TOP / SIDE dy %+.1f / %+.1f px · écart axial %.1f / %.1f px'%(axis,event['applique'],delta,unit,*np.median(self.offsets,axis=1),*np.median(self.tips,axis=1))
            self.set(self.summary);self.pack()
            return state
        except Exception as exc:
            event['erreur']=str(exc);record('interrompu');raise
    def bench6(self,action,phase):
        require(self.rail==180 and self.armed and self.base is None,'S7 à 180° requis')
        q=self.q.copy();goal=self.btarget
        delta=goal-q
        def select(f):
            v=np.round(q+f*delta,4)
            if path(q,v,180) and path(v,q,180) and path(v,Z,180) and path(Z,v,180):return v
        f=1.;v=select(f)
        if v is None:
            lo=0.;hi=1.
            for _ in range(19):
                self.check()
                mid=(lo+hi)/2
                if select(mid) is None:hi=mid
                else:lo=mid
            f=lo;v=select(f)
        if v is None:
            self.set('Trajectoire indisponible');return phase
        step=min(f,1/max(1,norm(delta/[1.,1.,.5,.6,.2,.5])))
        t=select(step)
        can=t is not None and pwm6(t)!=pwm6(q)
        text='Cible projetée '+str(v.tolist())+' · '+('pas '+str(t.tolist()) if can else 'aucun pas distinct')
        if action=='apply6' and can:
            self.eye.reset();self.move(t);phase='BENCH'
            text='Pas envoyé · '+text
        self.set(text)
        rec=dict(action=action,demandee=goal.tolist(),projetee=v.tolist(),avant=q.tolist(),apres=self.q.tolist(),pwm=self.ticks)
        self.save('banc6/'+str(time.time_ns())+'.json',rec);log('BANC6 '+json.dumps(rec))
        return phase
    def launch(self,e):
        a=e['a']
        if a=='stop':self.stop();return

        if a=='pause':
            if self.pause.is_set():self.pause.clear()
            else:self.pause.set()
            return
        require(self.busy.acquire(False),'Opération en cours')
        try:
            if a not in ('720','1080','1440'):self.check()
            require(e.get('g')==self.gen,'Actualiser la page')
            choices={'OFF':['swap','preview','zview','arm','720','1080','1440'],'READY':['simulate'],'OUT':['correct','reject','home'],'RETRAIT':['home'],'RECOVER':['correct','reject','home'],'FIN':['home','simulate'],'PARTIAL':['home','simulate'],'HALT':['home']}
            if self.phase in ('READY','BENCH') and self.armed and self.rail==180:
                choices.setdefault(self.phase,['home']).extend(['calc6','apply6'])
                if a in ('calc6','apply6'):
                    self.btarget=np.asarray(e.get('goal',[]),float)
                    require(self.btarget.shape==(6,) and np.isfinite(self.btarget).all() and max(abs(self.btarget))<=25,'Six valeurs finies requises')
            if self.phase in ('FIN','PARTIAL') and self.rail==120 and self.armed and self.c.live():
                choices[self.phase]+=['jog/'+j+'/'+sig+'/'+m for j in ('X','Y','Z','Pitch','Yaw') for sig in ('+','-') for m in ('normal','fin')]
            require(a in choices.get(self.phase,[]),'Étape incompatible')
            if a in ('preview','zview'):require(self.ready,'Chargement du modèle')
            if a not in ('reject','swap','preview','zview','720','1080','1440'):
                require(e.get('ok') is True and self.ready,'Confirmer le banc et attendre le modèle')
                require(shutil.disk_usage(ROOT).free>500000000,'Libérer 500 Mo')
            self.gen+=1;phase=self.phase;self.phase='BUSY'
            threading.Thread(target=self.work,args=(a,phase),daemon=True).start()
        except Exception:self.busy.release();raise
    def work(self,a,phase):
        try:
            if a in ('720','1080','1440'):
                mode={'720':(1280,720,30),'1080':(1920,1080,30),'1440':(2560,1440,15)}[a]
                if self.c.mode!=mode:
                    self.eye.reset();self.c.mode=mode;self.c.data[:]=[None,None]
                self.set('Mode demandé '+str(mode))
            else:
                self.check()
                if a=='swap':self.eye.reset();self.reverse=not self.reverse
                elif a=='zview':
                    self.eye.reset()
                    z=self.readZ('statique_'+str(time.time_ns()))
                    self.znote='SIDE indisponible' if z is None else 'SIDE · T02 %s de %.1f px par rapport à T01'%('plus bas' if z>0 else 'plus haut' if z<0 else 'au même niveau',abs(z))
                    self.set(self.znote)
                elif a=='preview':
                    self.set('Analyse sans moteur')
                    self.eye.detect();self.set('Vérifier les deux masques et le suivi')
                elif a in ('calc6','apply6'):phase=self.bench6(a,phase)
                elif a=='arm':phase=self.initial()
                elif a in ('simulate','reject'):
                    if a == 'simulate':
                        phase = self.simulate()
                    else:
                        self.on_action(a, 'BUSY')
                    self.measure('plan_'+str(time.time_ns()), True)
                    self.plan_residual = dict(dx=self.tips.tolist(), dy=self.offsets.tolist())
                    phase = 'OUT'
                    self.set('Mesure TOP/SIDE disponible · valider ou rejeter le plan')
                elif a.startswith('jog/'):phase=self.jog(a,phase)
                elif a=='correct':
                    self.on_action(a, 'BUSY')
                    phase=self.series()
                elif a=='home':self.pause.clear();phase=self.home()
                self.check()
                self.on_action(a, phase)
                self.check()
            self.phase=phase;self.gen+=1
        except Lost as ex:
            self.phase='OFF' if not self.armed else ('READY' if self.base is None else ('RETRAIT' if a in ('simulate','home') or a.startswith('jog/') else 'RECOVER'))
            self.set(str(ex)+' · vérifier les deux vues avant reprise');self.gen+=1
            self.pack()
        except Exception as ex:
            self.stop(str(ex));log(repr(ex))
        finally:self.pause.clear();self.publish();self.busy.release()
    def info(self):
        row=self.eye.current;display=self.eye.display
        score=None if row is None or self.base is None or self.nearImage is None else round(self.display_error(row[1]),2)
        zn=self.znote
        if self.rail==120 and self.phase in ('FIN','PARTIAL') and self.q is not None:
            room,change=self.roomZ(1)
            zn+=' · Z+ disponible %.4f mm'%room+('' if change else ' · aucun PWM supplémentaire')
        return dict(zn=zn,accel=vision.accelerate.status,gen=self.gen,phase='STOP' if self.abort.is_set() else self.phase,
            q=None if self.q is None else self.q.tolist(),rail=self.rail,ticks=self.ticks,
            i=self.i,note=self.note,summary=self.summary,zip=(self.run/'results.zip').exists(),
            features=[dict(message=f[1]) for f in display] if display else [],snap=bool(display),ready=self.ready,
            paused=self.pause.is_set(),lk=tracking.backend,hz=self.eye.freq if self.eye.trackers else 0,score=score,curve=self.curve,tracked=bool(self.eye.trackers),
            live=self.c.live(),cams=self.c.status[::-1] if self.reverse else self.c.status)
