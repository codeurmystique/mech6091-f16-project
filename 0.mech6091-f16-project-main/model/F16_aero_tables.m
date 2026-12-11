function T = F16_aero_tables(dataDir)
%F16_AERO_TABLES  Load the HIFI wind-tunnel tables (NASA TP-1538) into MATLAB.
% MECH 6091 F-16 project, outline item 2c (aerodynamic forces and moments).
% Put together with Claude, Nov 29, 2026.
%
% Reads the same .dat files as the course C code (hifi_F16_AeroData.c) and
% builds one linear interpolant per coefficient table, so the coefficients
% can be computed in MATLAB/Simulink without a C compiler.
%   T.(name)(alpha_deg, beta_deg, elevator_deg)   e.g. T.Cx(2.066, 0, -1.573)
% Interpolation: N-dimensional linear, as in the course mexndinterp.c.
% Outside a table's range the course code stops with an error; here the
% interpolant returns NaN and F16_aero_coeffs stops with an error.
% The tables are loaded once and kept in memory (persistent variable).
%
% dataDir: folder that holds the .dat files (the course package folder).

persistent cache cacheDir
if ~isempty(cache) && strcmp(cacheDir, dataDir), T = cache; return; end

% Breakpoint (axis) files, in degrees
ax.ALPHA1 = readDat(dataDir, 'ALPHA1.dat');   % alpha, -20 to 90 deg (20 points)
ax.ALPHA2 = readDat(dataDir, 'ALPHA2.dat');   % alpha, -20 to 45 deg (14 points)
ax.BETA1  = readDat(dataDir, 'BETA1.dat');    % beta,  -30 to 30 deg (19 points)
ax.DH1    = readDat(dataDir, 'DH1.dat');      % elevator, -25 to 25 deg (5 points)
ax.DH2    = readDat(dataDir, 'DH2.dat');      % elevator, -25, 0, 25 deg (3 points)

% name, data file, number of points per axis, axes (generated from the C code)
spec = {
    'Cx', 'CX0120_ALPHA1_BETA1_DH1_201.dat', [20 19 5], {'ALPHA1', 'BETA1', 'DH1'};
    'Cz', 'CZ0120_ALPHA1_BETA1_DH1_301.dat', [20 19 5], {'ALPHA1', 'BETA1', 'DH1'};
    'Cm', 'CM0120_ALPHA1_BETA1_DH1_101.dat', [20 19 5], {'ALPHA1', 'BETA1', 'DH1'};
    'Cy', 'CY0320_ALPHA1_BETA1_401.dat', [20 19], {'ALPHA1', 'BETA1'};
    'Cn', 'CN0120_ALPHA1_BETA1_DH2_501.dat', [20 19 3], {'ALPHA1', 'BETA1', 'DH2'};
    'Cl', 'CL0120_ALPHA1_BETA1_DH2_601.dat', [20 19 3], {'ALPHA1', 'BETA1', 'DH2'};
    'Cx_lef', 'CX0820_ALPHA2_BETA1_202.dat', [14 19], {'ALPHA2', 'BETA1'};
    'Cz_lef', 'CZ0820_ALPHA2_BETA1_302.dat', [14 19], {'ALPHA2', 'BETA1'};
    'Cm_lef', 'CM0820_ALPHA2_BETA1_102.dat', [14 19], {'ALPHA2', 'BETA1'};
    'Cy_lef', 'CY0820_ALPHA2_BETA1_402.dat', [14 19], {'ALPHA2', 'BETA1'};
    'Cn_lef', 'CN0820_ALPHA2_BETA1_502.dat', [14 19], {'ALPHA2', 'BETA1'};
    'Cl_lef', 'CL0820_ALPHA2_BETA1_602.dat', [14 19], {'ALPHA2', 'BETA1'};
    'CXq', 'CX1120_ALPHA1_204.dat', [20], {'ALPHA1'};
    'CZq', 'CZ1120_ALPHA1_304.dat', [20], {'ALPHA1'};
    'CMq', 'CM1120_ALPHA1_104.dat', [20], {'ALPHA1'};
    'CYp', 'CY1220_ALPHA1_408.dat', [20], {'ALPHA1'};
    'CYr', 'CY1320_ALPHA1_406.dat', [20], {'ALPHA1'};
    'CNr', 'CN1320_ALPHA1_506.dat', [20], {'ALPHA1'};
    'CNp', 'CN1220_ALPHA1_508.dat', [20], {'ALPHA1'};
    'CLp', 'CL1220_ALPHA1_608.dat', [20], {'ALPHA1'};
    'CLr', 'CL1320_ALPHA1_606.dat', [20], {'ALPHA1'};
    'delta_CXq_lef', 'CX1420_ALPHA2_205.dat', [14], {'ALPHA2'};
    'delta_CYr_lef', 'CY1620_ALPHA2_407.dat', [14], {'ALPHA2'};
    'delta_CYp_lef', 'CY1520_ALPHA2_409.dat', [14], {'ALPHA2'};
    'delta_CZq_lef', 'CZ1420_ALPHA2_305.dat', [14], {'ALPHA2'};
    'delta_CLr_lef', 'CL1620_ALPHA2_607.dat', [14], {'ALPHA2'};
    'delta_CLp_lef', 'CL1520_ALPHA2_609.dat', [14], {'ALPHA2'};
    'delta_CMq_lef', 'CM1420_ALPHA2_105.dat', [14], {'ALPHA2'};
    'delta_CNr_lef', 'CN1620_ALPHA2_507.dat', [14], {'ALPHA2'};
    'delta_CNp_lef', 'CN1520_ALPHA2_509.dat', [14], {'ALPHA2'};
    'Cy_r30', 'CY0720_ALPHA1_BETA1_405.dat', [20 19], {'ALPHA1', 'BETA1'};
    'Cn_r30', 'CN0720_ALPHA1_BETA1_503.dat', [20 19], {'ALPHA1', 'BETA1'};
    'Cl_r30', 'CL0720_ALPHA1_BETA1_603.dat', [20 19], {'ALPHA1', 'BETA1'};
    'Cy_a20', 'CY0620_ALPHA1_BETA1_403.dat', [20 19], {'ALPHA1', 'BETA1'};
    'Cy_a20_lef', 'CY0920_ALPHA2_BETA1_404.dat', [14 19], {'ALPHA2', 'BETA1'};
    'Cn_a20', 'CN0620_ALPHA1_BETA1_504.dat', [20 19], {'ALPHA1', 'BETA1'};
    'Cn_a20_lef', 'CN0920_ALPHA2_BETA1_505.dat', [14 19], {'ALPHA2', 'BETA1'};
    'Cl_a20', 'CL0620_ALPHA1_BETA1_604.dat', [20 19], {'ALPHA1', 'BETA1'};
    'Cl_a20_lef', 'CL0920_ALPHA2_BETA1_605.dat', [14 19], {'ALPHA2', 'BETA1'};
    'delta_CNbeta', 'CN9999_ALPHA1_brett.dat', [20], {'ALPHA1'};
    'delta_CLbeta', 'CL9999_ALPHA1_brett.dat', [20], {'ALPHA1'};
    'delta_Cm', 'CM9999_ALPHA1_brett.dat', [20], {'ALPHA1'};
    'eta_el', 'ETA_DH1_brett.dat', [5], {'DH1'};
};

T = struct();
for k = 1:size(spec, 1)
    [name, file, n, axes] = spec{k, :};
    data = readDat(dataDir, file);
    if numel(data) ~= prod(n)
        error('F16_aero_tables: %s has %d numbers, expected %d.', file, numel(data), prod(n));
    end
    grid = cellfun(@(a) ax.(a)(:), axes, 'UniformOutput', false);
    if numel(n) == 1
        T.(name) = griddedInterpolant(grid{1}, data(:), 'linear', 'none');
    else
        % The C code stores the first axis fastest, the same order as MATLAB.
        T.(name) = griddedInterpolant(grid, reshape(data, n), 'linear', 'none');
    end
end
cache = T; cacheDir = dataDir;
end

function v = readDat(dataDir, file)
f = fullfile(dataDir, file);
if ~exist(f, 'file'), error('F16_aero_tables: cannot find %s', f); end
v = sscanf(fileread(f), '%f')';     % numbers like +5.0 are read correctly
end
