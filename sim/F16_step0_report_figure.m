%% F16_step0_report_figure.m
% MECH 6091 F-16 project - Step 0 / 2c: one clean report figure from the
% 30-second no-input run of runF16Sim (HIFI, 10,000 ft, 600 ft/s).
% It reads the .txt file that runF16Sim saved, draws 8 panels (4 modes x 2) with correct
% labels (graphF16 always writes "LOFI" in the legend, even for HIFI), and
% prints how far each state moved from its trim value.
% Run it AFTER runF16Sim, from any folder.
clear; clc; close all;

%% 0. Settings (change these if your folders differ)
pkgDir = 'C:\Users\ogech\MATLAB Drive\MECH6091\F16_Russell (2003)_Original';
outDir = 'C:\Users\ogech\MATLAB Drive\MECH6091\figures\step0';
model  = 'hifi';                      % 'hifi' or 'lofi'
if ~exist(outDir,'dir'), mkdir(outDir); end

%% 1. Find the no-disturbance data file that runF16Sim saved
pattern = sprintf('*0.000*0.000*0.000_%smodel_alt10000_vel600.txt', model);
f = dir(fullfile(pkgDir, pattern));
if isempty(f), error('No file matching %s in %s. Run runF16Sim first.', pattern, pkgDir); end
file = fullfile(pkgDir, f(1).name);
fprintf('Reading %s\n', f(1).name);

% Same reading command graphF16 uses (23 columns, 3 header lines).
fmt = repmat('%f ', 1, 23);
[t, npos, epos, alt, phi, theta, psi, V, alpha, beta, p, q, r, ...
 nx, ny, nz, mach, qbar, ps, thr, ele, ail, rud] = ...
    textread(file, fmt, 'delimiter', ',', 'headerlines', 3); %#ok<DTXTRD>

%% 2. The figure: two panels per mode (spiral added as row 4)
figure('Color','w','Position',[100 60 1000 760]);
% Speed and altitude are drawn as CHANGE from trim, so the axis reads
% 0 to -0.256 ft/s and 0 to 5.357 ft instead of the confusing "x10^4" label.
panels = { ...
  V - V(1),     'Speed change \DeltaV (ft/s)',   'Phugoid';
  alt - alt(1), 'Altitude change \Deltah (ft)', 'Phugoid';
  alpha, 'Angle of attack \alpha (deg)', 'Short period';
  q,     'Pitch rate q (deg/s)',      'Short period';
  beta,  'Sideslip \beta (deg)',      'Dutch roll';
  p,     'Roll rate p (deg/s)',       'Dutch roll';
  phi,   'Bank angle \phi (deg)',     'Spiral (slow drift, no wobble)';
  psi,   'Heading \psi (deg)',        'Spiral (slow drift, no wobble)'};
% The roll mode is not shown: it has no wobble and lasts about 0.318 s,
% and it needs an aileron input to be seen (Step 2d / Step 3).
for k = 1:size(panels,1)
    subplot(4,2,k);
    plot(t, panels{k,1}, 'LineWidth', 1.2); grid on;
    ylabel(panels{k,2}); title(panels{k,3});
    if k >= 7, xlabel('Time (s)'); end
end
sgtitle(sprintf('F-16 %s, trimmed at 10,000 ft and 600 ft/s, no control input', upper(model)));

exportgraphics(gcf, fullfile(outDir, sprintf('step0_%s_trim_hold.png', model)), 'Resolution', 300);
savefig(gcf, fullfile(outDir, sprintf('step0_%s_trim_hold.fig', model)));

%% 3. Table for the report: largest change from the starting (trim) value
names = {'V (ft/s)','altitude (ft)','alpha (deg)','theta (deg)','beta (deg)', ...
         'phi (deg)','psi (deg)','p (deg/s)','q (deg/s)','r (deg/s)'};
data  = {V, alt, alpha, theta, beta, phi, psi, p, q, r};
fprintf('\n%-15s %12s %14s\n', 'State', 'Trim value', 'Max change');
for k = 1:numel(data)
    x = data{k};
    fprintf('%-15s %12.3f %14.5f\n', names{k}, x(1), max(abs(x - x(1))));
end
fprintf('\nFigure saved in %s\n', outDir);
