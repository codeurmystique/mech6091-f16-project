"""Compile both LaTeX documents offline using the existing Tectonic cache."""
from pathlib import Path
import hashlib, json, os, shutil, subprocess

root=Path(__file__).resolve().parents[1]
compiler=os.environ.get('CODEX_TECTONIC_PATH') or shutil.which('tectonic')
if not compiler:
    raise RuntimeError('Tectonic is unavailable; use a standard LaTeX toolchain.')
cache_candidates=[Path(os.environ['LOCALAPPDATA'])/'TectonicProject/Tectonic/cache',Path.home()/'AppData/Local/TectonicProject/Tectonic/cache']
source=next((p for p in cache_candidates if p.is_dir()),None)
cache=root/'build/tectonic_cache'
if source and not cache.is_dir():
    shutil.copytree(source,cache)
env=os.environ.copy()
if cache.is_dir():env['TECTONIC_CACHE_DIR']=str(cache)
for name,receipt in [('Final_Project_Report','report'),('Implementation_Guide','guide')]:
    cmd=[compiler,'-X','compile','--only-cached','--outfmt','pdf','--print','--untrusted',name+'.tex']
    result=subprocess.run(cmd,cwd=root/'report',env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,encoding='utf-8',errors='replace',check=False)
    pdf=root/'report'/(name+'.pdf')
    data={'command':cmd,'compiler':'tectonic','exitCode':result.returncode,'log':result.stdout,'pdfExists':pdf.exists(),'pdfPath':str(pdf),'cache_mode':'offline, workspace copy of existing cached resources'}
    if result.returncode==0 and pdf.exists():data['pdf_sha256']=hashlib.sha256(pdf.read_bytes()).hexdigest()
    (root/'evidence'/(receipt+'_compile.json')).write_text(json.dumps(data,indent=2),encoding='utf-8')
    if result.returncode!=0:
        print(result.stdout)
        raise RuntimeError('LaTeX compilation failed: '+name)
    print(name+': compiled successfully, '+str(pdf.stat().st_size)+' bytes')
