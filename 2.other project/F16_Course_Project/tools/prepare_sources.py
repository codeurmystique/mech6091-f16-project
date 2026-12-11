"""Prepare auditable MATLAB lookup metadata and read-only source previews."""
from pathlib import Path
import re, shutil, hashlib, json, subprocess
from pypdf import PdfReader
from PIL import Image, ImageDraw

root=Path(__file__).resolve().parents[1]
source=root.parent/'MATLAB-Simulink-Code_F16_Russell (2003)_Original'/'F16_Russell (2003)_Original'
for d in ['matlab','matlab/data','matlab/legacy','results','figures','report','presentation','demo','evidence','build']:
    (root/d).mkdir(parents=True,exist_ok=True)
for p in source.glob('*.dat'): shutil.copy2(p,root/'matlab/data'/p.name)
for name in ['nlplant.c','lofi_F16_AeroData.c','hifi_F16_AeroData.c','mexndinterp.c','nlplant.mexw64']:
    shutil.copy2(source/name,root/'matlab/legacy'/name)
# The binary opens data files relative to cwd; copy unchanged tables for portability.
for p in source.glob('*.dat'): shutil.copy2(p,root/'matlab/legacy'/p.name)
c=(source/'hifi_F16_AeroData.c').read_text()
cases=[]; metadata=[]
for match in re.finditer(r'double (_\w+)\([^)]*\)\s*\{(.*?)(?=\n\}[^\n]*End of function)',c,re.S):
    name,body=match.groups()
    filename=re.search(r'fp = fopen\("([^"]+)"',body)
    if not filename: continue
    axes=re.findall(r'X\[\d+\] = get(\w+)\(\)',body)
    dims=[int(v) for v in re.findall(r'ndinfo.nPoints\[\d+\] = (\d+)',body)]
    short=name[1:]
    grids=','.join("'"+a+"'" for a in axes)
    cases.append(f"    case '{short}', grids={{{grids}}}; shape=[{' '.join(map(str,dims))}]; file='{filename[1]}';")
    metadata.append(dict(name=short,file=filename[1],axes=axes,shape=dims))
lookup="""function y = f16_table(name,varargin)
% Course NASA tables: alpha fastest, then beta, then elevator (C linear index).
% Independent MATLAB interpolation; no silent extrapolation beyond table bounds.
persistent cache
if isempty(cache), cache=containers.Map; end
if ~isKey(cache,name)
  switch name
CASES
    otherwise, error('F16:Table','Unknown aerodynamic table %s',name);
  end
  folder=fullfile(fileparts(mfilename('fullpath')),'data');
  g=cellfun(@(s)load(fullfile(folder,[s '.dat'])),grids,'UniformOutput',false);
  g=cellfun(@(v)v(:),g,'UniformOutput',false);
  v=load(fullfile(folder,file));
  if numel(shape)==1, shape=[shape 1]; end
  cache(name)=griddedInterpolant(g,reshape(v,shape),'linear','none');
end
fun=cache(name); y=fun(varargin{:});
if ~isfinite(y), error('F16:Envelope','Query outside table %s',name); end
end
""".replace('CASES','\n'.join(cases))
(root/'matlab/f16_table.m').write_text(lookup)
(root/'evidence/aero_table_manifest.json').write_text(json.dumps(metadata,indent=2))
manifest={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in source.iterdir() if p.is_file()}
(root/'evidence/original_sha256.json').write_text(json.dumps(manifest,indent=2))
# Preserve extracted source text. The manual uses an old font encoding: decode /XX glyph tokens.
def decode_manual(text):
    special={'AC':'fi','AD':'fl','AE':'ff','AF':'ffi','B1':'#','B2':'&','B4':'(','B5':')','B6':'*','B7':'+','B8':',','B9':'-','BA':'.','BB':'/','BC':'0','BD':'1','BE':'2','BF':'3','C0':'4','C1':'5','C2':'6','C3':'7','C4':'8','C5':'9','CL':']'}
    def dec(m):
        s=m[1]
        if s in special:return special[s]
        n=int(s,36)-360
        return chr(n) if n>=32 else '/'+s
    return re.sub(r'/([A-Z0-9]{2})',dec,text)
for label,path in [('outline',root.parent/'MECH6091_Project Outline_F2026.pdf'),('base',next(root.parent.glob('MECH6091_Poject2*'))),('manual',source/'F16Manual.pdf')]:
    r=PdfReader(path); text='\n'.join(f'PAGE {i+1}\n'+p.extract_text() for i,p in enumerate(r.pages))
    if label=='manual':text=decode_manual(text)
    (root/'evidence'/f'{label}_text.txt').write_text(text,encoding='utf-8')
print(f'Prepared {len(cases)} high-fidelity lookup functions and preserved original source hashes.')
