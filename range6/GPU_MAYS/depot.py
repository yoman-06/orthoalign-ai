import zipfile,hashlib,subprocess as sp,tempfile,sys,shutil,re
from pathlib import Path
root=Path(__file__).resolve().parent
version='11.4.1.31-1+cuda13.4'
suffix='_'+version+'_arm64.deb'
def check(p,m):
 if not p:sys.exit(m)
def installed(n):
 a=sp.run(['dpkg-query','-W','-f=${Status} ${Version}',n],capture_output=True,text=True)
 if a.stdout.startswith('install ok installed '):
  check(a.stdout.endswith(' '+version),'Version différente déjà installée pour '+n+'. Aucun remplacement automatique.')
  return True
 return False
def sha(n):
 text=sp.check_output(['apt-cache','show',n+'='+version],text=True)
 for chunk in text.split('\n\n'):
  d=dict(row.split(': ',1) for row in chunk.splitlines() if ': ' in row and not row.startswith(' '))
  if d.get('Architecture')=='arm64' and d.get('Version')==version and d.get('Package')==n and re.fullmatch('[0-9a-f]{64}',d.get('SHA256','')):
   return d['SHA256']
 sys.exit('Index APT NVIDIA local incomplet pour '+n)
def main():
 check(sp.check_output(['dpkg','--print-architecture'],text=True).strip()=='arm64','Jetson ARM64 uniquement')
 check(sys.version_info[:2]==(3,12),'Python 3.12 requis')
 packages={n:int(size) for n,size,_ in (line.split() for line in (root/'paquets.txt').read_text().splitlines())}
 need=[n for n in packages if not installed(n)]
 if need:
  candidates=[root/'TensorRT.zip']
  for base in [Path.home()/'Downloads',Path.home()/'Desktop']:
   candidates.extend(base/d/'TensorRT.zip' for d in ('OrthoAlign_Live20/GPU_MAYS','GPU_MAYS','Mays/Jetson/GPU_MAYS','Live20_GPU_Mays/Mays/Jetson/GPU_MAYS'))
  archive=next((p for p in candidates if p.is_file()),None)
  check(archive is not None,'Copier TensorRT.zip dans GPU_MAYS.')
  print('Archive locale', archive)

  check(shutil.disk_usage(root).free>7_000_000_000,'Libérer au moins 7 Go.')
  with zipfile.ZipFile(archive) as z,tempfile.TemporaryDirectory(dir=root) as tmp:
   files=[]
   for n in need:
    name=n+suffix; f=Path(tmp)/name
    check(z.getinfo(name).file_size==packages[n],'Taille incorrecte '+n)
    expected=sha(n);h=hashlib.sha256()
    with z.open(name) as src,f.open('wb') as dst:
     while buf:=src.read(1024*1024):
      h.update(buf);dst.write(buf)
    check(h.hexdigest()==expected,'SHA256 incorrect '+n)
    print('SHA256 APT OK',name,flush=True);files.append(str(f))
   # APT simule uniquement. dpkg installe les archives déjà vérifiées.
   args=['apt-get','-s','--no-remove','--no-install-recommends','install',*files]
   result=sp.run(args,env={**__import__('os').environ,'LC_ALL':'C'},stdout=sp.PIPE,text=True)
   print(result.stdout,flush=True)
   check(result.returncode==0,'Simulation APT refusée, aucune installation.')
   other={row.split()[1].split(':')[0] for row in result.stdout.splitlines() if row.startswith(('Inst ','Remv '))}-set(need)
   check(not other,'Autres paquets requis '+str(other))
   print('Installation locale des paquets vérifiés avec dpkg',flush=True)
   sp.run(['sudo','dpkg','--install',*files],check=True)
 sp.run([sys.executable,'-c','import tensorrt as trt; print("TensorRT",trt.__version__)'],check=True)
if __name__=='__main__':main()
