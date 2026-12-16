"""One reader, one in-flight transaction. STOP can replace the pending request."""
import threading
from .common import require

class Link:
    def __init__(self,port):
        import serial
        self.tx=threading.Lock()
        self.pending=None
        self.fault=False
        self.dev=serial.Serial(port=None,baudrate=115200,timeout=.05,write_timeout=.5,exclusive=True)
        self.dev.dtr=False
        self.dev.rts=False
        self.dev.port=port
        self.dev.open()
        self.dev.reset_input_buffer()
        self.reader=threading.Thread(target=self.listen,daemon=True)
        self.reader.start()

    def close(self):
        self.dev.close()
        self.reader.join(timeout=.3)

    def listen(self):
        data=bytearray()
        try:
            while self.dev.is_open:
                ch=self.dev.read(1)
                if not ch:continue
                if ch!=b'\n':
                    data+=ch
                    require(len(data)<512,'Trame trop longue')
                    continue
                line=data.decode('ascii','replace').strip()
                data.clear()
                if not line:continue
                with self.tx:
                    job=self.pending
                    if job is None:continue
                    if job['op']=='STOP' and line!='OK STOP':continue
                    job['answer']=line
                    self.pending=None
                    job['event'].set()
        except Exception:
            with self.tx:
                self.fault=True
                if self.pending:
                    self.pending['event'].set()
                    self.pending=None

    def ask(self,line,timeout=1.,guard=None):
        op=line.split()[0]
        job={'op':op,'answer':'','event':threading.Event()}
        with self.tx:
            if self.pending:
                require(op=='STOP','USB occupé')
                if self.pending['op']=='STOP':
                    job=self.pending
                else:
                    self.pending['answer']='ERR STOP'
                    self.pending['event'].set()
                    self.pending=None
            if self.pending is None:
                require(not self.fault or op=='STOP','USB à réinitialiser')
                if guard:guard()
                self.pending=job
                try:
                    raw=(line+'\n').encode('ascii')
                    require(self.dev.write(raw)==len(raw),'Écriture série incomplète')
                except Exception:
                    self.fault=True
                    self.pending=None
                    raise
        if not job['event'].wait(timeout):
            with self.tx:
                if self.pending is job:
                    self.pending=None
                    self.fault=True
            raise TimeoutError(op+' sans réponse')
        ans=job['answer']
        if ans.startswith('ERR'):raise ValueError(ans)
        require(ans,'Port fermé')
        return ans

    def state(self):
        require(self.ask('PING')=='PONG','PING incorrect')
        fields=self.ask('ETAT').split()
        require(len(fields)==5 and fields[0]=='STATE' and fields[1] in ('0','1')
                and fields[2] in ('0','1'),'ETAT incorrect')
        u=int(fields[3])
        mx=float(fields[4])
        require(950<=u<=1500 and 0<mx<1000,'État S7 hors limites')
        return fields[1]=='1',fields[2]=='1',u,mx

    def move(self,line,guard):
        op=line.split()[0]
        require(op in ('POSE','ALIGN','HOME','S7_MM'),'Commande interdite')
        try:
            ack=self.ask(line,12.,guard)
            if op=='S7_MM':
                require(ack.startswith('OK S7_MM ') and abs(float(ack[9:])-float(line.split()[1]))<1e-6,'ACK S7 incorrect')
            else:
                require(ack=='OK '+op,'ACK incorrect '+ack)
            return ack
        except Exception as e:
            if str(e)!='ERR STOP':
                try:require(self.ask('STOP',1.)=='OK STOP','STOP non confirmé')
                except Exception as err: raise RuntimeError('STOP non confirmé : vérifier AU') from err
            raise
