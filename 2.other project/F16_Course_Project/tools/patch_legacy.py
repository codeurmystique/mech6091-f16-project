from pathlib import Path
p=Path(__file__).resolve().parents[1]/'matlab/legacy/nlplant.c'
s=p.read_text()
old='dZdQ = (cbar/(2*vt))*(Czq + delta_Cz_lef*dlef);'
assert s.count(old)==1
s=s.replace(old,'dZdQ = (cbar/(2*vt))*(Czq + delta_Czq_lef*dlef); /* Project correction: LEF pitch-rate increment */')
guard='''if (nrhs != 1 || nlhs != 1 || !mxIsDouble(prhs[0]) || mxIsComplex(prhs[0]) || mxIsSparse(prhs[0])) {
  mexErrMsgIdAndTxt("F16:Input","One real full double 18-by-1 input and one output are required.");
}
#define XU prhs[0]'''
s=s.replace('#define XU prhs[0]',guard)
(p.parent/'nlplant_corrected.c').write_text(s)
print('Created corrected C source; the original source/binary remain unchanged. Compilation is optional and unverified on this host.')
