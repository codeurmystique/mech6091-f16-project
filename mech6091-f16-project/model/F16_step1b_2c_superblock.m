%% F16_step1b_2c_superblock.m
% MECH 6091 F-16 project - outline items 1b and 2c, together:
%   1b: "Build an alternative MATLAB/Simulink simulation model for the
%        mathematical model you obtained and compare with the available model."
%   2c: "Determine all forces and moments ... Build a Simulink block for each
%        force and moment term and connect them to the Simulink block you have
%        built in Step 1. Group all blocks into a superblock."
% Put together with Claude, Nov 29, 2026.
%
% WHAT IT DOES
%  Part 1  Checks our MATLAB model (F16_ours_xdot = 2c forces/moments + 1b
%          equations) against the course model nlplant at the trim point and
%          at 200 random flight states. They should agree to about 1e-10.
%  Part 2  Builds the Simulink model F16_ours.slx, block by block, and groups
%          the aircraft blocks into one superblock "F-16 nonlinear (ours)":
%            Atmosphere -> Leading-edge flap -> Aerodynamic coefficients
%            -> Aero forces, Aero moments, Thrust force, Gravity force
%            -> Total force -> Equations of motion -> States (integrator)
%  Part 3  Flies the superblock from the trim with elevator, aileron and rudder
%          doublets, flies the course model nlplant with the same inputs
%          (ode45), and compares all states.
%
% NEEDS: the model\ folder functions (F16_aero_tables, F16_aero_coeffs,
%        F16_atmos, F16_lef_schedule, F16_forces_moments, F16_eom,
%        F16_ours_xdot, F16_blk_*.m), the course package folder (nlplant.mexw64
%        and the .dat tables), and step2d_results.mat (trim point).
% No C compiler needed: the wind-tunnel tables are read directly in MATLAB.

clear; clc; close all; bdclose all;

%% 0. Settings
base   = 'C:\Users\ogech\MATLAB Drive\MECH6091';
pkgDir = fullfile(base, 'F16_Russell (2003)_Original');   % nlplant + .dat tables
modDir = fullfile(base, 'model');                          % our functions and model
figDir = fullfile(base, 'figures', 'step1b');
if ~exist(figDir, 'dir'), mkdir(figDir); end
addpath(modDir); addpath(pkgDir);
setappdata(0, 'F16_dataDir', pkgDir);                      % used by F16_blk_coeffs
S2 = load(fullfile(base, 'figures', 'step2d', 'step2d_results.mat'), 'xu');
xu_trim = S2.xu(:);
x0    = xu_trim(1:12);                  % trim states
u_trm = xu_trim(13:16);                 % trim thrust, elevator, aileron, rudder
r2d = 180/pi;

%% Part 1. Our MATLAB model vs nlplant (no Simulink)
oldDir = cd(pkgDir);                    % nlplant reads its .dat files from here
cleanup = onCleanup(@() cd(oldDir));
rng(1); worst = 0; worstTrim = 0;
for k = 0:200
    xu = [xu_trim(1:17); 1];
    if k > 0                            % random state inside the tables
        xu(3)  = 5000 + 35000*rand;     xu(4) = -1 + 2*rand;   xu(5) = -0.5 + rand;
        xu(6)  = -3 + 6*rand;           xu(7) = 300 + 600*rand;
        xu(8)  = (-15 + 55*rand)/r2d;   xu(9) = (-25 + 50*rand)/r2d;
        xu(10:12) = -1 + 2*rand(3,1);   xu(13) = 1000 + 18000*rand;
        xu(14) = -24 + 48*rand; xu(15) = -21 + 42*rand; xu(16) = -29 + 58*rand;
        xu(17) = 25*rand;
    end
    a = nlplant(xu);  b = F16_ours_xdot(xu, pkgDir);
    d = max(abs(a(1:12) - b(:)));
    if k == 0, worstTrim = d; end
    worst = max(worst, d);
end
fprintf('===== Part 1: our MATLAB model vs course nlplant =====\n');
fprintf('Largest difference at the trim point   : %.2e\n', worstTrim);
fprintf('Largest difference over 200 random states: %.2e\n', worst);

%% Inputs for Parts 2 and 3: trim + doublets (deg), zero-order hold
t_u = (0:0.001:10)';
U = repmat(u_trm', numel(t_u), 1);
U(:,2) = U(:,2) + 1*(t_u>=1 & t_u<2) - 1*(t_u>=2 & t_u<3);   % elevator doublet
U(:,3) = U(:,3) + 1*(t_u>=4 & t_u<5) - 1*(t_u>=5 & t_u<6);   % aileron doublet
U(:,4) = U(:,4) + 1*(t_u>=7 & t_u<8) - 1*(t_u>=8 & t_u<9);   % rudder doublet
u_ctrl = [t_u U];
uFun = @(t) interp1(t_u, U, min(t, t_u(end)), 'previous')';

%% Part 2. Build the Simulink model and the superblock
mdl = 'F16_ours';
mdlFile = fullfile(modDir, [mdl '.slx']);
if exist(mdlFile, 'file'), delete(mdlFile); end
new_system(mdl);
set_param(mdl, 'Solver', 'ode45', 'StopTime', '10', 'RelTol', '1e-7', 'MaxStep', '0.01');
assignin('base', 'x0', x0); assignin('base', 'u_ctrl', u_ctrl);
assignin('base', 'S_w', 300); assignin('base', 'b_w', 30); assignin('base', 'c_w', 11.32);

IMF = 'simulink/User-Defined Functions/Interpreted MATLAB Function';
blk = @(name) [mdl '/' name];
pos = @(c, r) [60+170*c, 40+90*r, 180+170*c, 80+90*r];

add_block('simulink/Sources/From Workspace', blk('Controls'), 'VariableName', 'u_ctrl', ...
          'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value', ...
          'Position', pos(0,4));
add_block('simulink/Signal Routing/Demux', blk('Split controls'), 'Outputs', '[1 3]', 'Position', pos(1,4));
add_block('simulink/Continuous/Integrator', blk('States'), 'InitialCondition', 'x0', 'Position', pos(6,2));
add_block(IMF, blk('Atmosphere'), 'MATLABFcn', 'F16_blk_atmos', 'OutputDimensions', '3', 'Position', pos(1,0));
add_block('simulink/Signal Routing/Demux', blk('Split atmosphere'), 'Outputs', '[1 1 1]', 'Position', pos(2,0));
add_block('simulink/Signal Routing/Mux', blk('Mux flap'), 'Inputs', '2', 'Position', pos(2,1));
add_block(IMF, blk('Leading-edge flap'), 'MATLABFcn', 'F16_blk_lef', 'OutputDimensions', '1', 'Position', pos(3,1));
add_block('simulink/Signal Routing/Mux', blk('Mux coeffs'), 'Inputs', '3', 'Position', pos(3,3));
add_block(IMF, blk('Aerodynamic coefficients'), 'MATLABFcn', 'F16_blk_coeffs', 'OutputDimensions', '6', 'Position', pos(4,3));
add_block('simulink/Signal Routing/Demux', blk('Split coeffs'), 'Outputs', '[3 3]', 'Position', pos(5,3));
add_block('simulink/Math Operations/Product', blk('qbar x CF'), 'Position', pos(5,0));
add_block('simulink/Math Operations/Gain', blk('Aero forces'), 'Gain', 'S_w', 'Position', pos(6,0));
add_block('simulink/Math Operations/Product', blk('qbar x CM'), 'Position', pos(5,1));
add_block('simulink/Math Operations/Gain', blk('Aero moments'), 'Gain', 'diag([S_w*b_w S_w*c_w S_w*b_w])', ...
          'Multiplication', 'Matrix(K*u)', 'Position', pos(6,1));
add_block('simulink/Math Operations/Gain', blk('Thrust force'), 'Gain', '[1;0;0]', ...
          'Multiplication', 'Matrix(K*u)', 'Position', pos(2,4));
add_block(IMF, blk('Gravity force'), 'MATLABFcn', 'F16_blk_gravity', 'OutputDimensions', '3', 'Position', pos(3,5));
add_block('simulink/Math Operations/Sum', blk('Total force'), 'Inputs', '+++', 'Position', pos(7,0));
add_block('simulink/Signal Routing/Mux', blk('Mux EOM'), 'Inputs', '3', 'Position', pos(7,2));
add_block(IMF, blk('Equations of motion'), 'MATLABFcn', 'F16_blk_eom', 'OutputDimensions', '12', 'Position', pos(8,2));
add_block('simulink/Sinks/To Workspace', blk('x_ours'), 'VariableName', 'x_ours', ...
          'SaveFormat', 'Array', 'Position', pos(9,4));

L = @(a, b) add_line(mdl, a, b, 'autorouting', 'smart');
L('Controls/1', 'Split controls/1');
L('States/1', 'Atmosphere/1');            L('Atmosphere/1', 'Split atmosphere/1');
L('States/1', 'Mux flap/1');              L('Atmosphere/1', 'Mux flap/2');
L('Mux flap/1', 'Leading-edge flap/1');
L('States/1', 'Mux coeffs/1');            L('Controls/1', 'Mux coeffs/2');
L('Leading-edge flap/1', 'Mux coeffs/3');
L('Mux coeffs/1', 'Aerodynamic coefficients/1');
L('Aerodynamic coefficients/1', 'Split coeffs/1');
L('Split atmosphere/2', 'qbar x CF/1');   L('Split coeffs/1', 'qbar x CF/2');
L('qbar x CF/1', 'Aero forces/1');
L('Split atmosphere/2', 'qbar x CM/1');   L('Split coeffs/2', 'qbar x CM/2');
L('qbar x CM/1', 'Aero moments/1');
L('Split controls/1', 'Thrust force/1');
L('States/1', 'Gravity force/1');
L('Aero forces/1', 'Total force/1');      L('Thrust force/1', 'Total force/2');
L('Gravity force/1', 'Total force/3');
L('States/1', 'Mux EOM/1');               L('Total force/1', 'Mux EOM/2');
L('Aero moments/1', 'Mux EOM/3');
L('Mux EOM/1', 'Equations of motion/1');
L('Equations of motion/1', 'States/1');
L('States/1', 'x_ours/1');
% unused outputs: terminate them so Simulink does not warn
add_block('simulink/Sinks/Terminator', blk('T1'), 'Position', pos(3,0)+[0 0 -90 -10]);
add_block('simulink/Sinks/Terminator', blk('T2'), 'Position', pos(3,0)+[0 20 -90 10]);
add_block('simulink/Sinks/Terminator', blk('T3'), 'Position', pos(2,5)+[0 0 -90 -10]);
L('Split atmosphere/1', 'T1/1'); L('Split atmosphere/3', 'T2/1'); L('Split controls/2', 'T3/1');

% Group every aircraft block into one superblock (outline 2c)
names = {'Split controls','States','Atmosphere','Split atmosphere','Mux flap', ...
         'Leading-edge flap','Mux coeffs','Aerodynamic coefficients','Split coeffs', ...
         'qbar x CF','Aero forces','qbar x CM','Aero moments','Thrust force', ...
         'Gravity force','Total force','Mux EOM','Equations of motion','T1','T2','T3'};
h = cellfun(@(n) get_param(blk(n), 'Handle'), names);
try
    Simulink.BlockDiagram.createSubsystem(h);
    sb = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'SubSystem');
    set_param(sb{1}, 'Name', 'F-16 nonlinear (ours)');
    fprintf('\nSuperblock "F-16 nonlinear (ours)" created.\n');
catch err
    fprintf('\nCould not group into a superblock automatically (%s).\n', err.message);
    fprintf('Select the aircraft blocks in the diagram and press Ctrl+G to group them.\n');
end
save_system(mdl, mdlFile);

%% Part 3. Fly both models with the same inputs and compare
fprintf('\n===== Part 3: Simulink superblock vs course nlplant (10 s, doublets) =====\n');
tic; out = sim(mdl); tSim = toc;
tS = out.tout; xS = out.get('x_ours');
[tS, iu] = unique(tS, 'last'); xS = xS(iu, :);   % drop repeated time points at input jumps
fprintf('Simulink run time: %.1f s\n', tSim);

f = @(t, x) courseRates(t, x, uFun);
opts = odeset('RelTol', 1e-9, 'AbsTol', 1e-9, 'MaxStep', 0.01);
[tC, xC] = ode45(f, [0 10], x0, opts);

tg = (0:0.01:10)';
xs = interp1(tS, xS, tg);  xc = interp1(tC, xC, tg);
lab = {'north (ft)','east (ft)','altitude (ft)','\phi (deg)','\theta (deg)','\psi (deg)', ...
       'V (ft/s)','\alpha (deg)','\beta (deg)','p (deg/s)','q (deg/s)','r (deg/s)'};
scale = [1 1 1 r2d r2d r2d 1 r2d r2d r2d r2d r2d];
fprintf('%-14s %14s\n', 'State', 'Largest diff');
for i = 1:12
    fprintf('%-14s %14.3e\n', strrep(lab{i}, '\', ''), max(abs(xs(:,i) - xc(:,i)))*scale(i));
end

show = [7 3 5 8 11 9 10 12 4];
fig = figure('Name', 'Superblock vs course model', 'Color', 'w', 'Position', [80 60 1100 750]);
for k = 1:9
    i = show(k);
    subplot(3,3,k); plot(tg, xs(:,i)*scale(i), tg, xc(:,i)*scale(i), '--', 'LineWidth', 1.2);
    grid on; ylabel(lab{i}); if k > 6, xlabel('Time (s)'); end
    if k == 1, legend('Our superblock (Simulink)', 'Course model nlplant', 'Location', 'best'); end
end
sgtitle('Elevator (1-3 s), aileron (4-6 s) and rudder (7-9 s) doublets from trim, HIFI');
exportgraphics(fig, fullfile(figDir, 'step1b_superblock_vs_course.png'), 'Resolution', 300);
savefig(fig, fullfile(figDir, 'step1b_superblock_vs_course.fig'));
open_system(mdl);
fprintf('\nModel saved: %s\nFigure saved in %s\n', mdlFile, figDir);

%% Local function: the course model's state rates with the same flap schedule
function xd = courseRates(t, x, uFun)
    u = uFun(t);
    [~, qbar, ps] = F16_atmos(x(3), max(x(7), 0.01));
    lef = F16_lef_schedule(x(8)*180/pi, qbar, ps);
    xd = nlplant([x; u; lef; 1]);
    xd = xd(1:12);
end
