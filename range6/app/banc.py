from pathlib import Path
import threading as th,time,os,json,serial,sys
import cv2 as cv
from .control import *
from . import vision
now=time.monotonic
ROOT=Path(__file__).resolve().parents[1]
def require(ok,msg):
    if not ok:raise ValueError(msg)
def log(s):
    with open(ROOT/'logs/events.log','a') as f:print(time.strftime('%F %T'),s,file=f)
    print(s,flush=True)

class Cameras:
    def __init__(self):
        self.mode=(1280,720,30);self.threads=[];self.data=[None,None];self.seq=[0,0];self.status=['attente']*2
        self.overlay=[None,None];self.exit=False
        for i,n in enumerate(['TOP','SIDE']):
            t=th.Thread(target=self.reader,args=(i,n),daemon=True);self.threads.append(t);t.start()
    def reader(self,i,n):
        dev=os.environ.get(n,('/dev/video0','/dev/video2')[i])
        while not self.exit:
            c=None
            try:
                c=cv.VideoCapture(dev,cv.CAP_V4L2)
                require(c.isOpened(),dev+' indisponible')
                c.set(cv.CAP_PROP_FOURCC,cv.VideoWriter_fourcc(*'MJPG'))
                mode=self.mode
                for key,val in [(3,mode[0]),(4,mode[1]),(5,mode[2]),(38,1)]:c.set(key,val)
                count=0;start=now();rate='…'
                while not self.exit and self.mode==mode:
                    ok,img=c.read();ts=now()
                    require(ok,'capture perdue '+dev)
                    h,w=img.shape[:2]
                    require(w*9==16*h,'Choisir mode 16:9 '+dev)
                    if rate=='…' and count==0:
                        fps=c.get(5)
                        codec=int(c.get(6)).to_bytes(4,'little').decode('ascii','replace')
                        log(f'{dev} pilote {codec} {w}×{h} {fps:.2f} fps')
                    count+=1
                    if ts-start>=2:
                        rate=f'{count/(ts-start):.1f}';count=0;start=ts
                    self.status[i]=f'{dev} {w}×{h} · {rate} fps lus · pilote {fps:.1f}'
                    if (w,h)!=mode[:2] or abs(fps-mode[2])>.5:self.status[i]+=' · mode non confirmé'
                    if self.mode!=mode:break
                    self.seq[i]+=1
                    self.data[i]=(ts,cv.resize(img,(960,540),interpolation=cv.INTER_AREA),self.seq[i],img)
            except Exception as e:
                self.data[i]=None;self.status[i]=str(e);time.sleep(.8)
            finally:
                if c is not None:c.release()
    def snapshot(self):
        t=now()
        while now()-t<2:
            a,b=self.data
            if a and b and min(a[0],b[0])>t and abs(a[0]-b[0])<.09:return [a,b]
            time.sleep(.015)
        raise ValueError('Paire Top/Side indisponible ou décalée')
    def live(self):
        return all(a and now()-a[0]<.65 for a in self.data)

class Station:
    def __init__(self,cams):
        self.c=cams;self.busy=th.Lock();self.tx=th.Lock();self.abort=th.Event()
        self.io="Aucun ordre envoyé";self.port=None;self.armed=False;self.q=None;self.ref=None;self.J=None
        self.note='Vision disponible sans ESP32';self.beat=0;self.cls=0
        self.res='';self.phase='INIT';self.mode='';self.snap_flag=False
    def publish(self):
        sink=getattr(self,'sink',None)
        if sink and self.q is not None:
            sink(dict(t_ns=time.time_ns(),source='live_s7',phase=self.phase,pose_cmd=self.q.tolist(),rail_deg=self.rail,pwm=self.ticks,stop=self.abort.is_set(),status=self.note))
    def set(self,t):
        self.note=t;log(t);self.publish()
    def check(self):
        require(not self.abort.is_set(),'Arrêt verrouillé')
        require(now()-self.beat<2.5,'Dashboard déconnecté')
        require(self.c.live(),'Caméra déconnectée')
    def write(self,s):
        with self.tx:
            if s!='stop':self.check()
            self.port.write((s+'\n').encode())
            if s not in ('ping','id'):self.io='TX '+s;log(self.io)
    def stop(self):
        self.abort.set();self.armed=False;self.phase='STOP'
        if self.port and getattr(self,"verified",False):
            try:self.write('stop')
            except Exception:pass
        self.set("STOP · consigne figée si possible. Couple résiduel possible. Inspecter avant redémarrage.")
    def open(self):
        if self.port and self.verified:return
        dev=port_name()
        self.verified=False;self.port=serial.Serial(dev,115200,timeout=.06,write_timeout=.3,exclusive=True)
        time.sleep(2.1);self.port.reset_input_buffer()
        self.write('id');end=now()+2
        while now()<end:
            line=self.port.readline().decode(errors='ignore').strip()
            if line.startswith('OA6 '):
                self.io='RX '+line;log(self.io)
                require(line=='OA6 READY','État ESP32 '+line+' · vérifier AU, NVS et firmware')
                self.verified=True
                return
        raise ValueError('Identification OA6 absente. Firmware CH6 requis.')
    def send(self,target,arm=False):
        target=np.round(target,4)
        require(valid(target),'Trajectoire hors enveloppe')
        require(arm or self.armed,'Armer au HOME')
        self.check()
        try:
            self.write('arm' if arm else ('step5 ' if getattr(self,'rail',None)==120 else 'move ')+' '.join('%.4f'%v for v in target))
            end=now()+5;ping=now()
            while now()<end:
                self.check()
                if now()-ping>.18:self.write('ping');ping=now()
                s=self.port.readline().decode(errors='replace').strip()
                if not s:continue
                if not s.startswith('POS '):self.io='RX '+s;log(self.io)
                if s.startswith('SAT '):
                    values=list(map(float,s.split()[1:]))
                    require(len(values)==7 and 0<values[0]<1,'SAT invalide')
                    target=np.array(values[1:])
                    require(valid(target),'Cible SAT invalide')
                    self.summary='Limite ESP32 · cible retenue '+str(target)
                    log(self.summary)
                    continue
                if s=='ACK':continue
                require(s.startswith(('POS ','DONE ')),'ESP32 '+s)
                fields=s.split()
                require(len(fields)==14,'Trame OA6 incomplète')
                q=np.array(list(map(float,fields[1:7])))
                self.ticks=list(map(int,fields[7:]))
                require(len(q)==6 and np.isfinite(q).all(),'Trame POS')
                self.q=q;self.pose_time=time.time_ns();self.publish()
                if s.startswith('DONE '):
                    require(np.max(abs(q-target))<.001,'Commande incomplète')
                    with self.lock:
                        self.check();self.armed=True
                    time.sleep(.30);self.check();return
            raise ValueError('Délai ESP32')
        except Exception:
            self.stop();raise
def port_name():
    pin=os.getenv('ORTHO_ESP') or os.getenv('ESP','')
    if pin:
        require(os.path.exists(pin),'Port configuré absent '+pin)
        return pin
    p=Path('/dev/esp32_hexapod')
    if p.exists():return str(p)
    all_ports=sorted([*Path('/dev').glob('ttyUSB*'),*Path('/dev').glob('ttyACM*')])
    require(len(all_ports)==1,'Brancher uniquement le P09 en USB série. Ports détectés '+str([p.name for p in all_ports]))
    target=all_ports[0]
    return next((str(d) for d in Path('/dev/serial/by-id').glob('*') if d.resolve()==target),str(target))
def cameras():
    if bool(os.getenv('TOP'))!=bool(os.getenv('SIDE')):raise ValueError('Préciser TOP et SIDE ensemble')
    if os.getenv('TOP') and os.getenv('SIDE'):
        require(os.path.realpath(os.environ['TOP'])!=os.path.realpath(os.environ['SIDE']),'Caméras identiques')
        return
    from pathlib import Path as P
    found={}
    for d in sorted(P('/sys/class/video4linux').glob('video*')):
        dev='/dev/'+d.name
        usb=next((a for a in d.resolve().parents if (a/'idVendor').exists()),None)
        if usb is None or usb in found:continue
        c=cv.VideoCapture(dev,cv.CAP_V4L2)
        try:
            if c.isOpened() and c.read()[0]:found[usb]=dev
        finally:c.release()
    require(len(found)==2,'Deux caméras USB nécessaires '+str(found))
    os.environ['TOP'],os.environ['SIDE']=found.values()
    log('Caméras '+str(found))
