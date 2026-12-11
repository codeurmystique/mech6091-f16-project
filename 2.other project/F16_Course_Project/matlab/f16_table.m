function y = f16_table(name,varargin)
% Course NASA tables: alpha fastest, then beta, then elevator (C linear index).
% Independent MATLAB interpolation; no silent extrapolation beyond table bounds.
persistent cache
if isempty(cache), cache=containers.Map; end
if ~isKey(cache,name)
  switch name
    case 'Cx', grids={'ALPHA1','BETA1','DH1'}; shape=[20 19 5]; file='CX0120_ALPHA1_BETA1_DH1_201.dat';
    case 'Cz', grids={'ALPHA1','BETA1','DH1'}; shape=[20 19 5]; file='CZ0120_ALPHA1_BETA1_DH1_301.dat';
    case 'Cm', grids={'ALPHA1','BETA1','DH1'}; shape=[20 19 5]; file='CM0120_ALPHA1_BETA1_DH1_101.dat';
    case 'Cy', grids={'ALPHA1','BETA1'}; shape=[20 19]; file='CY0320_ALPHA1_BETA1_401.dat';
    case 'Cn', grids={'ALPHA1','BETA1','DH2'}; shape=[20 19 3]; file='CN0120_ALPHA1_BETA1_DH2_501.dat';
    case 'Cl', grids={'ALPHA1','BETA1','DH2'}; shape=[20 19 3]; file='CL0120_ALPHA1_BETA1_DH2_601.dat';
    case 'Cx_lef', grids={'ALPHA2','BETA1'}; shape=[14 19]; file='CX0820_ALPHA2_BETA1_202.dat';
    case 'Cz_lef', grids={'ALPHA2','BETA1'}; shape=[14 19]; file='CZ0820_ALPHA2_BETA1_302.dat';
    case 'Cm_lef', grids={'ALPHA2','BETA1'}; shape=[14 19]; file='CM0820_ALPHA2_BETA1_102.dat';
    case 'Cy_lef', grids={'ALPHA2','BETA1'}; shape=[14 19]; file='CY0820_ALPHA2_BETA1_402.dat';
    case 'Cn_lef', grids={'ALPHA2','BETA1'}; shape=[14 19]; file='CN0820_ALPHA2_BETA1_502.dat';
    case 'Cl_lef', grids={'ALPHA2','BETA1'}; shape=[14 19]; file='CL0820_ALPHA2_BETA1_602.dat';
    case 'CXq', grids={'ALPHA1'}; shape=[20]; file='CX1120_ALPHA1_204.dat';
    case 'CZq', grids={'ALPHA1'}; shape=[20]; file='CZ1120_ALPHA1_304.dat';
    case 'CMq', grids={'ALPHA1'}; shape=[20]; file='CM1120_ALPHA1_104.dat';
    case 'CYp', grids={'ALPHA1'}; shape=[20]; file='CY1220_ALPHA1_408.dat';
    case 'CYr', grids={'ALPHA1'}; shape=[20]; file='CY1320_ALPHA1_406.dat';
    case 'CNr', grids={'ALPHA1'}; shape=[20]; file='CN1320_ALPHA1_506.dat';
    case 'CNp', grids={'ALPHA1'}; shape=[20]; file='CN1220_ALPHA1_508.dat';
    case 'CLp', grids={'ALPHA1'}; shape=[20]; file='CL1220_ALPHA1_608.dat';
    case 'CLr', grids={'ALPHA1'}; shape=[20]; file='CL1320_ALPHA1_606.dat';
    case 'delta_CXq_lef', grids={'ALPHA2'}; shape=[14]; file='CX1420_ALPHA2_205.dat';
    case 'delta_CYr_lef', grids={'ALPHA2'}; shape=[14]; file='CY1620_ALPHA2_407.dat';
    case 'delta_CYp_lef', grids={'ALPHA2'}; shape=[14]; file='CY1520_ALPHA2_409.dat';
    case 'delta_CZq_lef', grids={'ALPHA2'}; shape=[14]; file='CZ1420_ALPHA2_305.dat';
    case 'delta_CLr_lef', grids={'ALPHA2'}; shape=[14]; file='CL1620_ALPHA2_607.dat';
    case 'delta_CLp_lef', grids={'ALPHA2'}; shape=[14]; file='CL1520_ALPHA2_609.dat';
    case 'delta_CMq_lef', grids={'ALPHA2'}; shape=[14]; file='CM1420_ALPHA2_105.dat';
    case 'delta_CNr_lef', grids={'ALPHA2'}; shape=[14]; file='CN1620_ALPHA2_507.dat';
    case 'delta_CNp_lef', grids={'ALPHA2'}; shape=[14]; file='CN1520_ALPHA2_509.dat';
    case 'Cy_r30', grids={'ALPHA1','BETA1'}; shape=[20 19]; file='CY0720_ALPHA1_BETA1_405.dat';
    case 'Cn_r30', grids={'ALPHA1','BETA1'}; shape=[20 19]; file='CN0720_ALPHA1_BETA1_503.dat';
    case 'Cl_r30', grids={'ALPHA1','BETA1'}; shape=[20 19]; file='CL0720_ALPHA1_BETA1_603.dat';
    case 'Cy_a20', grids={'ALPHA1','BETA1'}; shape=[20 19]; file='CY0620_ALPHA1_BETA1_403.dat';
    case 'Cy_a20_lef', grids={'ALPHA2','BETA1'}; shape=[14 19]; file='CY0920_ALPHA2_BETA1_404.dat';
    case 'Cn_a20', grids={'ALPHA1','BETA1'}; shape=[20 19]; file='CN0620_ALPHA1_BETA1_504.dat';
    case 'Cn_a20_lef', grids={'ALPHA2','BETA1'}; shape=[14 19]; file='CN0920_ALPHA2_BETA1_505.dat';
    case 'Cl_a20', grids={'ALPHA1','BETA1'}; shape=[20 19]; file='CL0620_ALPHA1_BETA1_604.dat';
    case 'Cl_a20_lef', grids={'ALPHA2','BETA1'}; shape=[14 19]; file='CL0920_ALPHA2_BETA1_605.dat';
    case 'delta_CNbeta', grids={'ALPHA1'}; shape=[20]; file='CN9999_ALPHA1_brett.dat';
    case 'delta_CLbeta', grids={'ALPHA1'}; shape=[20]; file='CL9999_ALPHA1_brett.dat';
    case 'delta_Cm', grids={'ALPHA1'}; shape=[20]; file='CM9999_ALPHA1_brett.dat';
    case 'eta_el', grids={'DH1'}; shape=[5]; file='ETA_DH1_brett.dat';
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
