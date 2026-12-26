"""Exécution TensorRT sur le GPU du Jetson et sélection des primitives de redimensionnement."""
import ctypes as C, ctypes.util, subprocess, hashlib, os, shutil, time
from pathlib import Path
import numpy as np
import cv2 as cv
ROOT=Path(__file__).resolve().parents[1]
status={'yolo':'Initialisation','image':'OpenCV CPU','ms':None}
engine=None
gpu_cv=False
native=None

def resize(im,size,interpolation=cv.INTER_LINEAR):
    global gpu_cv,native
    if gpu_cv:
        try:
            m=cv.cuda_GpuMat()
            m.upload(im)
            return cv.cuda.resize(m,size,interpolation=interpolation).download()
        except Exception as exc:
            print('OpenCV CUDA indisponible',exc)
            gpu_cv=False;status['image']='OpenCV CPU'
    if native is not None and im.dtype==np.uint8 and im.ndim==3 and im.shape[2]==3 and interpolation==cv.INTER_LINEAR:
        src=np.ascontiguousarray(im)
        out=np.empty((size[1],size[0],3),np.uint8)
        if native(C.c_void_p(src.ctypes.data),im.shape[1],im.shape[0],C.c_void_p(out.ctypes.data),*size)==0:return out
        print('Échec redimensionnement GPU');native=None;status['image']='OpenCV CPU'
    return cv.resize(im,size,interpolation=interpolation)

def cuda(code):
    if code:raise RuntimeError('CUDA '+str(code))
class Driver:
    """Interface minimale du pilote CUDA pour les Jetson sans libcudart autonome."""
    def __init__(self):
        self.api=a=C.CDLL('libcuda.so.1')
        cuda(a.cuInit(0))
        self.dev=C.c_int()
        cuda(a.cuDeviceGet(C.byref(self.dev),0))
        self.primary=C.c_void_p()
        cuda(a.cuDevicePrimaryCtxRetain(C.byref(self.primary),self.dev))
        self.cudaMalloc=a.cuMemAlloc_v2
        self.cudaFree=a.cuMemFree_v2
        self.cudaStreamCreate=lambda p:a.cuStreamCreate(p,0)
        self.cudaStreamSynchronize=a.cuStreamSynchronize
        self.cudaStreamDestroy=a.cuStreamDestroy_v2
    def cudaSetDevice(self,_device):
        return self.api.cuCtxSetCurrent(self.primary)
    def cudaMemcpy(self,dst,src,size,direction):
        if direction==1:return self.api.cuMemcpyHtoD_v2(dst,src,size)
        if direction==2:return self.api.cuMemcpyDtoH_v2(dst,src,size)
        raise ValueError('Direction inconnue')
    def close(self):
        self.api.cuDevicePrimaryCtxRelease_v2(self.dev)

def build_python(trt,logger,path,tmp):
    print('Compilation locale TensorRT Python sur GPU. Attendre la fin.',flush=True)
    builder=trt.Builder(logger)
    network=builder.create_network(0)
    parser=trt.OnnxParser(network,logger)
    if not parser.parse(path.read_bytes()):
        raise RuntimeError(str([str(parser.get_error(i)) for i in range(parser.num_errors)]))
    config=builder.create_builder_config()
    config.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE,768*1024*1024)
    inp=network.get_input(0)
    if -1 in tuple(inp.shape):
        shape=(1,3,768,768)
        profile=builder.create_optimization_profile()
        profile.set_shape(inp.name,shape,shape,shape)
        config.add_optimization_profile(profile)
    blob=builder.build_serialized_network(network,config)
    if blob is None:raise RuntimeError('TensorRT Python, compilation impossible')
    tmp.write_bytes(bytes(blob))

class TRT:
    def __init__(self,path):
        import tensorrt as trt
        self.trt=trt
        try:self.lib=lib=C.CDLL(ctypes.util.find_library('cudart') or 'libcudart.so')
        except OSError:self.lib=lib=Driver()
        cuda(lib.cudaSetDevice(0))
        self.ptr={};self.stream=C.c_void_p()
        exe=shutil.which('trtexec') or '/usr/src/tensorrt/bin/trtexec'
        self.logger=trt.Logger(trt.Logger.WARNING)
        trt.init_libnvinfer_plugins(self.logger,'')
        self.rt=trt.Runtime(self.logger)
        cache=ROOT/'engines';cache.mkdir(exist_ok=True)
        key=hashlib.sha256(path.read_bytes()+trt.__version__.encode()+os.uname().nodename.encode()).hexdigest()[:18]
        for fp in ([True,False] if int(trt.__version__.split('.')[0])<11 else [False]):
            label='FP16' if fp else 'ONNX'
            out=cache/(key+'-'+label+'.engine')
            if out.exists():
                self.net=self.rt.deserialize_cuda_engine(out.read_bytes())
                if self.net:break
                out.unlink()
            status['yolo']='Construction TensorRT '+label
            tmp=out.with_suffix('.partial')
            if os.access(exe,os.X_OK):
                try:
                    cmd=[exe,'--onnx='+str(path),'--saveEngine='+str(tmp),'--skipInference','--memPoolSize=workspace:768']
                    with (ROOT/'logs/trt.log').open('a') as f:
                        subprocess.run(cmd,stdout=f,stderr=subprocess.STDOUT,timeout=1200,check=True)
                    if not tmp.is_file():raise RuntimeError('Pas de moteur trtexec')
                except (OSError,RuntimeError,subprocess.SubprocessError):
                    build_python(trt,self.logger,path,tmp)
            else:build_python(trt,self.logger,path,tmp)
            self.net=self.rt.deserialize_cuda_engine(tmp.read_bytes())
            if self.net:tmp.replace(out);break
        else:raise RuntimeError('Construction impossible, consulter logs/trt.log')
        self.ctx=self.net.create_execution_context()
        names=[self.net.get_tensor_name(i) for i in range(self.net.num_io_tensors)]
        self.input,=[n for n in names if self.net.get_tensor_mode(n)==trt.TensorIOMode.INPUT]
        if set(names)!={self.input,'output0','output1'}:raise ValueError(str(names))
        if -1 in tuple(self.net.get_tensor_shape(self.input)) and not self.ctx.set_input_shape(self.input,(1,3,768,768)):raise ValueError('Entrée 768 incompatible')
        cuda(lib.cudaStreamCreate(C.byref(self.stream)))
        self.cpu={}
        if tuple(self.ctx.get_tensor_shape(self.input))!=(1,3,768,768):raise ValueError('Entrée 768 incompatible')
        for n in names:
            shape=tuple(self.ctx.get_tensor_shape(n))
            if min(shape)<=0 or self.net.get_tensor_dtype(n)!=trt.float32:raise ValueError((n,shape))
            self.cpu[n]=np.empty(shape,dtype=np.float32)
            p=C.c_void_p()
            cuda(lib.cudaMalloc(C.byref(p),C.c_size_t(self.cpu[n].nbytes)))
            self.ptr[n]=p
            if not self.ctx.set_tensor_address(n,p.value):raise RuntimeError(n)
        self.name='TensorRT GPU · '+label
    def run(self,x):
        cuda(self.lib.cudaSetDevice(0))
        if x.shape!=self.cpu[self.input].shape or x.dtype!=np.float32:raise ValueError('Entrée invalide')
        x=np.ascontiguousarray(x)
        cuda(self.lib.cudaMemcpy(self.ptr[self.input],C.c_void_p(x.ctypes.data),C.c_size_t(x.nbytes),1))
        if not self.ctx.execute_async_v3(self.stream.value):raise RuntimeError('TensorRT execute_async_v3')
        cuda(self.lib.cudaStreamSynchronize(self.stream))
        for n in ('output0','output1'):
            y=self.cpu[n]
            cuda(self.lib.cudaMemcpy(C.c_void_p(y.ctypes.data),self.ptr[n],C.c_size_t(y.nbytes),2))
        return [self.cpu['output0'],self.cpu['output1']]
    def __del__(self):
        if not hasattr(self,'lib'):return
        self.lib.cudaSetDevice(0)
        for p in getattr(self,'ptr',{}).values():self.lib.cudaFree(p)
        if getattr(self,'stream',None):self.lib.cudaStreamDestroy(self.stream)
        if isinstance(self.lib,Driver):self.lib.close()

def setup(path):
    global engine,gpu_cv,native
    if os.getenv('OA_CPU')=='1':return
    try:
        if cv.cuda.getCudaEnabledDeviceCount()>0 and hasattr(cv.cuda,'resize'):
            gpu_cv=True;status['image']='OpenCV CUDA'
        elif (ROOT/'engines/resize.so').exists():
            native=C.CDLL(str(ROOT/'engines/resize.so')).oa_resize
            status['image']=(ROOT/'engines/resize.txt').read_text().strip()
        if native or gpu_cv:
            a=np.random.default_rng(17).integers(0,256,(120,160,3),dtype=np.uint8)
            if np.max(np.abs(resize(a,(89,65)).astype(float)-cv.resize(a,(89,65))))>2:raise ValueError('écart de redimensionnement')
    except Exception as e:
        native=None;gpu_cv=False;status['image']='OpenCV CPU';print(e)
    try:engine=TRT(path)
    except Exception as e:print('TensorRT indisponible',repr(e))
ort_sessions = {}

def infer(path,im,nets,t):
    try:
        if t not in ort_sessions:
            return infer_native(path,im,nets,t)
    except cv.error:
        import onnxruntime as ort
        ort_sessions[t] = ort.InferenceSession(str(path), providers=['CPUExecutionProvider'])
    start = time.monotonic()
    session = ort_sessions[t]
    x = np.full((768,768,3),114,np.uint8)
    x[168:600] = resize(im,(768,432))
    blob = cv.dnn.blobFromImage(x,1/255.,swapRB=True)
    result = session.run(['output0','output1'], {session.get_inputs()[0].name:blob})
    status.update(yolo='ONNX Runtime CPU', ms=round(1000*(time.monotonic()-start)))
    return result

def infer_native(path,im,nets,t):
    global engine
    start=time.monotonic()
    x=np.full((768,768,3),114,np.uint8);x[168:600]=resize(im,(768,432))
    blob=cv.dnn.blobFromImage(x,1/255.,swapRB=True)
    if engine:
        try:
            out=engine.run(blob)
            if out[0].shape[1]!=39 or out[1].shape[1]!=32 or not all(np.isfinite(z).all() for z in out):raise ValueError('sorties invalides')
            status['yolo']=engine.name
            status['ms']=round(1000*(time.monotonic()-start))
            return out
        except Exception as e:
            print('TensorRT erreur',repr(e));engine=None
    if t not in nets:
        cv.setNumThreads(2)
        net=cv.dnn.readNetFromONNX(str(path));nets[t]=net
        status['yolo']='OpenCV CPU'
        try:
            if os.getenv('OA_CPU')!='1' and cv.dnn.DNN_TARGET_CUDA_FP16 in cv.dnn.getAvailableTargets(cv.dnn.DNN_BACKEND_CUDA):
                net.setPreferableBackend(cv.dnn.DNN_BACKEND_CUDA);net.setPreferableTarget(cv.dnn.DNN_TARGET_CUDA_FP16)
                status['yolo']='OpenCV DNN CUDA'
        except Exception:pass
    net=nets[t]
    try:
        net.setInput(blob);out=net.forward(['output0','output1'])
    except cv.error:
        if status['yolo']!='OpenCV DNN CUDA':raise
        net=nets[t]=cv.dnn.readNetFromONNX(str(path));status['yolo']='OpenCV CPU'
        net.setInput(blob);out=net.forward(['output0','output1'])
    status['ms']=round(1000*(time.monotonic()-start))
    return out
