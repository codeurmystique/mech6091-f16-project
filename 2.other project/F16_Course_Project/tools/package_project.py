"""Validate final artifacts, preserve reference PDFs and create a portable ZIP."""
from pathlib import Path
import hashlib, json, shutil, zipfile, csv
from pypdf import PdfReader
from xml.etree import ElementTree as ET

root=Path(__file__).resolve().parents[1]
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return json.loads(p.read_text(encoding='utf-8-sig'))
original=root.parent/'MATLAB-Simulink-Code_F16_Russell (2003)_Original'/'F16_Russell (2003)_Original'
baseline=read(root/'evidence/original_sha256.json')
assert all(sha(original/name)==value for name,value in baseline.items()),'An original source file changed.'
for name in ['acceptance_checks','boundary_checks','pure_lqi_verification','controllability_verification']:
    assert read(root/'results'/f'{name}.json')['status']=='PASS'
assert read(root/'results/delivery_verification.json')['status']=='PASS'
assert read(root/'results/fresh_simulink_smoke.json')['status']=='PASS'
assert len(read(root/'results/simulink_verification.json'))==5
for name in ['report','guide']:
    receipt=read(root/'evidence'/f'{name}_compile.json')
    assert receipt['exitCode']==0 and receipt['pdfExists']
    if 'pdf_sha256' in receipt:
        assert sha(Path(receipt['pdfPath']))==receipt['pdf_sha256']
report=root/'report/Final_Project_Report.pdf';guide=root/'report/Implementation_Guide.pdf'
assert 'exttt' not in '\n'.join(p.extract_text() for p in PdfReader(report).pages)
deck=root/'presentation/F16_Project_Presentation.pptx'
receipt=read(root/'build/presentation/validation-final.json')
assert receipt['finalSha256']==sha(deck)
assert receipt['packageIntegrity']['finding_count']==0 and receipt['presentationLayout']['finding_count']==0
shutil.copy2(root/'build/presentation/validation-final.json',root/'evidence/presentation_validation.json')
with zipfile.ZipFile(deck) as z:
    slides=[n for n in z.namelist() if n.startswith('ppt/slides/slide') and n.endswith('.xml')]
    notes=[n for n in z.namelist() if n.startswith('ppt/notesSlides/notesSlide') and n.endswith('.xml')]
    assert len(slides)==len(notes)==21
for name,shape in [('A_full.csv',(12,12)),('B_full.csv',(12,4))]:
    rows=list(csv.reader((root/'results'/name).open()))
    assert len(rows)==shape[0] and all(len(row)==shape[1] for row in rows)
for name in ['F16_Linear_Autopilot','F16_Nonlinear_Autopilot','F16_Russell_Comparison']:
    with zipfile.ZipFile(root/'matlab'/f'{name}.slx') as z:
        assert z.testzip() is None
        ET.fromstring(z.read('simulink/blockdiagram.xml'))
docs=root/'source_documents';docs.mkdir(exist_ok=True)
for p in [root.parent/'MECH6091_Project Outline_F2026.pdf',next(root.parent.glob('MECH6091_Poject2*.pdf')),original/'F16Manual.pdf']:
    shutil.copy2(p,docs/p.name)
verification={
    'technical_checks':'PASS','original_course_files_unchanged':True,
    'report_pages':len(PdfReader(report).pages),'guide_pages':len(PdfReader(guide).pages),
    'presentation_slides':21,'matlab_experiments':10,'simulink_comparisons':7,
    'simulink_execution_mode':'MATLAB R2022b -nojvm -batch',
    'fresh_delivery_checks':{'design_reproduction':'PASS','perturbed_core_samples':100,'nominal_nonlinear_step_s':120,'saved_MATLAB_raw_trajectories_checked':10},
    'fresh_simulink_checks':read(root/'results/fresh_simulink_smoke.json'),
    'full_duration_simulink_evidence':'Saved successful full comparisons; final fresh checks repeat 10 s of each of the three models.',
    'primary_altitude_m':10000,'primary_speed_ms':200,
    'optional_corrected_C_compilation':'Not executed; no C compiler selected',
    'pending_team_information':['Student IDs','Laura full name','Actual individual contributions'],
    'media':read(root/'results/media_verification.json'),
    'report_sha256':sha(report),'guide_sha256':sha(guide),'presentation_sha256':sha(deck),
}
(root/'evidence/final_package_verification.json').write_text(json.dumps(verification,indent=2),encoding='utf-8')
excluded_files={'probe.mat','manual_text.txt','deliverable_sha256.json'}
files=sorted(p for p in root.rglob('*') if p.is_file() and not {'build','slprj','__pycache__'}.intersection(p.relative_to(root).parts) and p.name not in excluded_files and p.suffix not in {'.slxc','.asv','.pyc'})
manifest={str(p.relative_to(root)).replace('\\','/'):sha(p) for p in files}
(root/'evidence/deliverable_sha256.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
files.append(root/'evidence/deliverable_sha256.json')
target=root.parent/'F16_Course_Project_Package.zip'
with zipfile.ZipFile(target,'w',zipfile.ZIP_DEFLATED,compresslevel=6) as z:
    for p in files:z.write(p,Path(root.name)/p.relative_to(root))
with zipfile.ZipFile(target) as z:
    assert z.testzip() is None
    assert len(z.namelist())==len(set(z.namelist())), 'Duplicate archive entries.'
    entries=set(z.namelist())
    for p in [report,guide,deck,root/'demo/circle_flight.mp4',root/'demo/rectangle_flight.mp4']:
        assert (Path(root.name)/p.relative_to(root)).as_posix() in entries
    for name,value in manifest.items():
        data=z.read((Path(root.name)/name).as_posix())
        assert hashlib.sha256(data).hexdigest()==value, 'Archive hash mismatch: '+name
print(json.dumps({'archive':str(target),'archive_bytes':target.stat().st_size,'files':len(files),'verification':verification},indent=2))
