%% F16_step3h_noise_and_fixes.m
% MECH 6091 F-16 project - Step 3h:
% "How would you modify your design to account for random errors in the
%  measurements and nonlinearities in the dynamics?"
% Put together with Claude, Dec 9, 2026.
%
% GOAL (plain words): answer 3h with evidence, not only words. We add realistic
% sensor noise to the Step 3f flight (our autopilot + the professor's nonlinear
% F-16), see what it does, then test two fixes:
%   FIX 1 (random measurement errors): low-pass filters on the measurements,
%          so the surfaces stop chattering. Price: a little delay (phase lag).
%   FIX 2 (nonlinearities): a small INTEGRAL on the heading error, switched on
%          only within 2 deg of the target ("conditional integration", a simple
%          anti-windup). It removes the 0.36 deg heading offset that the real,
%          slightly asymmetric jet left in 3f.
% Gain scheduling and full anti-windup (the other answers to 3h) are explained
% in the report; this script shows the two we can test directly.
%
% The script does 6 things:
%   1. trims the nonlinear F-16 (same as 3f) and loads all gains
%   2. copies sim\F16_step3f_nonlinear_CL.slx to sim\F16_step3h_CL.slx and adds:
%        "Sensor noise"   10 random signals, one per measured state
%        "Low-pass filters" first-order filter per measurement, wc/(s + wc)
%        inside Autopilot: heading integral with a 2 deg band
%      each piece has an on/off switch (noise_on, filt_on, KIpsi = 0 means off)
%   3. flies the 3f climbing turn (+330 ft, +10 deg, constant speed) 4 times:
%        R1 baseline (= 3f)       R2 + sensor noise
%        R3 + noise + filters     R4 + noise + filters + heading integral (final)
%   4. prints tracking results and surface activity (how hard the actuators work)
%   5. plots the four runs and a zoom on the surfaces
%   6. saves figures and step3h_results.mat
%
% Noise levels (1 standard deviation, typical of aircraft-grade sensors):
%   V 0.5 ft/s | alpha, beta 0.1 deg | theta, phi 0.05 deg | psi 0.1 deg |
%   p, q, r 0.1 deg/s | h 3 ft, sampled at 100 Hz
% Filter cut-offs wc (rad/s): V 5 | alpha 30 | theta 30 | q 40 | h 2 |
%   beta 30 | phi 30 | p 40 | r 30 | psi 5. Fast loops (alpha, q, p) get high
%   cut-offs so the delay stays small; slow loops (h, V, psi) can filter hard.
%
% INPUT : sim\F16_step3f_nonlinear_CL.slx and the results files used by 3f
% OUTPUT: sim\F16_step3h_CL.slx, figures\step3h\*

clear; clc; close all; bdclose all;

%% 0. Settings
base   = 'C:\Users\ogech\MATLAB Drive\MECH6091';
pkgDir = fullfile(base, 'F16_Russell (2003)_Original');
simDir = fullfile(base, 'sim');
figDir = fullfile(base, 'figures', 'step3h');
src    = 'F16_step3f_nonlinear_CL';
mdl    = 'F16_step3h_CL';
alt_ft = 10000;  vel_fps = 600;  fidelity = 1;
tStep  = 5;  Tend = 60;  dt = 0.005;
noise_sd = [0.5 0.1 0.05 0.1 3 0.1 0.05 0.1 0.1 0.1]';   % V a th q h b phi p r psi
wc       = [5 30 30 40 2 30 30 40 30 5]';                % rad/s
KIpsi_final = 0.1;   psi_band = 2;                       % heading integral
if ~exist(figDir, 'dir'), mkdir(figDir); end
addpath(genpath(pkgDir));  r2d = 180/pi;
load_system('F16_Actuator_Library');
cd(pkgDir);

%% 1. Trim and gains (same as 3f)
global altitude velocity fi_flag_Simulink
global phi psi p q r phi_weight theta_weight psi_weight
altitude = alt_ft;  velocity = vel_fps;  fi_flag_Simulink = fidelity;
phi = 0; psi = 0; p = 0; q = 0; r = 0;
phi_weight = 10; theta_weight = 10; psi_weight = 10;
UX = [5000; -0.09; 8.49*pi/180; 0.01; -0.01];
opts = optimset('TolFun',1e-10,'TolX',1e-10,'MaxFunEvals',5e4,'MaxIter',1e4,'Display','off');
prevCost = Inf;
for k = 1:10
    [UX, cost] = fminsearch(@trimfun, UX, opts);
    if prevCost - cost <= 1e-12*max(1, prevCost), break; end
    prevCost = cost;
end
[cost, ~, xu] = trimfun(UX);
trim_state = xu(1:12);  trim_thrust = xu(13);  trim_control = [xu(14); xu(15); xu(16)];
fprintf('Trim: alpha %.3f deg, thrust %.3f lb, elevator %.3f deg, cost %.2e\n', ...
        xu(8)*r2d, trim_thrust, trim_control(1), cost);
S  = load(fullfile(base,'figures','step3_altSpeed','step3_altSpeed_results.mat'));
S3 = load(fullfile(base,'figures','step3_lateral','step3_lateral_results.mat'));
Cmeas = zeros(10,12);
Cmeas(1,7) = 1;  Cmeas(2,8) = r2d;  Cmeas(3,5) = r2d;  Cmeas(4,11) = r2d;  Cmeas(5,3) = 1;
Cmeas(6,9) = r2d;  Cmeas(7,4) = r2d;  Cmeas(8,10) = r2d;  Cmeas(9,12) = r2d;  Cmeas(10,6) = r2d;
y0 = Cmeas*trim_state;
vars = struct('Ka',S.Ka,'Kq',S.Kq,'KP',S.KP,'KI',S.KI,'KV',S.KV,'KIV',S.KIV,'Kh',S.Kh, ...
              'Kr',S3.Kr,'Kp_roll',S3.Kp,'Kphi',S3.Kphi,'Kpsi',S3.Kpsi,'tau_w',S3.tau_w, ...
              'trim_state',trim_state,'trim_thrust',trim_thrust,'trim_control',trim_control, ...
              'fi_flag_Simulink',fidelity,'Cmeas',Cmeas,'y0',y0,'tStep',tStep, ...
              'h_step',330,'V_step',0,'psi_step',10,'delta_T',dt, ...
              'noise_var',noise_sd.^2,'wc',wc,'noise_on',0,'filt_on',0, ...
              'KIpsi',0,'psi_band',psi_band);
fn = fieldnames(vars);
for i = 1:numel(fn), assignin('base', fn{i}, vars.(fn{i})); end

%% 2. Copy the 3f model and add noise, filters, heading integral
load_system(fullfile(simDir, [src '.slx']));
mdlFile = fullfile(simDir, [mdl '.slx']);
if exist(mdlFile, 'file'), delete(mdlFile); end
save_system(src, mdlFile);                 % same model saved under the new name F16_step3h_CL
if bdIsLoaded(src), close_system(src, 0); end
if ~bdIsLoaded(mdl), load_system(mdlFile); end

delete_line(mdl, 'Sensors/1', 'Autopilot/4');
add_block('simulink/Sources/Random Number', [mdl '/Sensor noise'], 'Mean','zeros(10,1)', ...
          'Variance','noise_var', 'Seed','(11:20)''', 'SampleTime','0.01', 'Position',[520 560 580 600]);
add_block('simulink/Math Operations/Gain', [mdl '/Noise switch'], 'Gain','noise_on', 'Position',[620 560 680 600]);
add_block('simulink/Math Operations/Sum', [mdl '/Add noise'], 'Inputs','++', 'Position',[720 500 750 540]);
add_block('simulink/Continuous/State-Space', [mdl '/Low-pass filters'], 'A','-diag(wc)', ...
          'B','diag(wc)', 'C','eye(10)', 'D','zeros(10)', 'Position',[800 440 900 480]);
add_block('simulink/Math Operations/Gain', [mdl '/Filters on'],  'Gain','filt_on',   'Position',[940 440 1000 480]);
add_block('simulink/Math Operations/Gain', [mdl '/Filters off'], 'Gain','1-filt_on', 'Position',[940 520 1000 560]);
add_block('simulink/Math Operations/Sum', [mdl '/Measurement used'], 'Inputs','++', 'Position',[1040 480 1070 520]);
L = @(a, b) add_line(mdl, a, b, 'autorouting', 'smart');
L('Sensors/1','Add noise/1');  L('Sensor noise/1','Noise switch/1');  L('Noise switch/1','Add noise/2');
L('Add noise/1','Low-pass filters/1');  L('Low-pass filters/1','Filters on/1');
L('Add noise/1','Filters off/1');
L('Filters on/1','Measurement used/1');  L('Filters off/1','Measurement used/2');
L('Measurement used/1','Autopilot/4');

AP = [mdl '/Autopilot'];
delete_line(AP, 'K_psi/1', 'Bank error/1');
add_block('simulink/User-Defined Functions/Fcn', [AP '/Integrate only near target'], 'Position',[600 760 720 790]);
try
    set_param([AP '/Integrate only near target'], 'Expression', 'u*(abs(u)<psi_band)');
catch
    set_param([AP '/Integrate only near target'], 'Expr', 'u*(abs(u)<psi_band)');
end
add_block('simulink/Math Operations/Gain', [AP '/K_I_psi'], 'Gain','KIpsi', 'Position',[750 760 800 790]);
add_block('simulink/Continuous/Integrator', [AP '/Heading integral'], 'Position',[830 760 860 790]);
add_block('simulink/Math Operations/Sum', [AP '/Heading PI sum'], 'Inputs','++', 'Position',[900 700 925 740]);
la = @(a, b) add_line(AP, a, b, 'autorouting', 'smart');
la('Heading error/1','Integrate only near target/1');
la('Integrate only near target/1','K_I_psi/1');  la('K_I_psi/1','Heading integral/1');
la('K_psi/1','Heading PI sum/1');  la('Heading integral/1','Heading PI sum/2');
la('Heading PI sum/1','Bank error/1');
save_system(mdl, mdlFile);
fprintf('Model built: %s\n', mdlFile);
try, print(['-s' mdl], '-dpng', fullfile(figDir, 'step3h_diagram.png')); catch, end

%% 3-4. Four runs of the climbing turn
runs = {'R1 baseline (3f)',                     0, 0, 0;
        'R2 + sensor noise',                    1, 0, 0;
        'R3 + noise + filters',                 1, 1, 0;
        'R4 + noise + filters + heading integral', 1, 1, KIpsi_final};
t = (0:0.01:Tend)';  after = t >= tStep;  ta = t(after) - tStep;  late = t >= 30;
res = struct();
fprintf('\n===== STEP 3h: climbing turn (+330 ft, +10 deg) on the NONLINEAR F-16 =====\n');
fprintf('%-42s %8s %8s %9s %9s %9s %9s %9s\n', 'Run', 'h OS %', 'h ts s', 'psi 60s', 'psi ts s', ...
        'de rate', 'da rate', 'dr rate');
for k = 1:4
    [name, nOn, fOn, Ki] = runs{k,:};
    assignin('base','noise_on',nOn);  assignin('base','filt_on',fOn);  assignin('base','KIpsi',Ki);
    out = sim(mdl);
    Y = interp1(out.tout, out.get('nl_out'), t);
    x = Y(:,1:12);  u = Y(:,13:16);
    dh = x(:,3) - trim_state(3);  dpsi = (x(:,6) - trim_state(6))*r2d;  bank = x(:,4)*r2d;
    ih = stepinfo(dh(after), ta, 330, 'SettlingTimeThreshold', 0.05);
    ip = stepinfo(dpsi(after), ta, 10, 'SettlingTimeThreshold', 0.05);
    rate = abs(diff(u(:,2:4))) / 0.01;                       % surface rates, deg/s
    rms_rate = sqrt(mean(rate(late(2:end),:).^2, 1));        % RMS after 30 s (steady flight)
    fprintf('%-42s %8.3f %8.3f %9.3f %9.3f %9.3f %9.3f %9.3f\n', name, ih.Overshoot, ih.SettlingTime, ...
            dpsi(end), ip.SettlingTime, rms_rate);
    res(k).name = name; res(k).t = t; res(k).x = x; res(k).u = u; res(k).dh = dh;
    res(k).dpsi = dpsi; res(k).bank = bank; res(k).rms_rate = rms_rate; res(k).ih = ih; res(k).ip = ip;
end
fprintf(['\nColumns: altitude overshoot and settling time; heading at 60 s and settling time;\n' ...
         'RMS surface rate (deg/s) of elevator, aileron, rudder after 30 s = how hard the actuators work.\n']);

%% 5. Plots
cols = lines(4);
f1 = figure('Name','Step3h tracking', 'Units','normalized', 'OuterPosition',[0.05 0.05 0.7 0.85]);
tiledlayout(3,1,'TileSpacing','compact');
sig = {'dh','dpsi','bank'};  lbl = {'\Deltah (ft)','\Delta\psi heading (deg)','\phi bank (deg)'};
for s = 1:3
    nexttile; hold on; grid on;
    for k = 1:4, plot(t, res(k).(sig{s}), 'Color', cols(k,:), 'LineWidth', 1.1); end
    ylabel(lbl{s});
    if s == 1, legend({res.name}, 'Location','southeast'); end
end
xlabel('Time (s)');
sgtitle('Step 3h: climbing turn on the nonlinear F-16, four versions of the design');
f2 = figure('Name','Step3h surfaces zoom', 'Units','normalized', 'OuterPosition',[0.1 0.05 0.7 0.85]);
tiledlayout(3,1,'TileSpacing','compact');
names = {'Elevator (deg)','Aileron (deg)','Rudder (deg)'};
zoomIdx = t >= 30 & t <= 35;
for s = 1:3
    nexttile; hold on; grid on;
    for k = [2 3 4], plot(t(zoomIdx), res(k).u(zoomIdx, s+1), 'Color', cols(k,:), 'LineWidth', 1.1); end
    ylabel(names{s});
    if s == 1, legend({res(2:4).name}, 'Location','best'); end
end
xlabel('Time (s)');
sgtitle('Surfaces between 30 and 35 s: noise makes them chatter; filters calm them');
exportgraphics(f1, fullfile(figDir,'step3h_tracking.png'), 'Resolution', 300);
exportgraphics(f2, fullfile(figDir,'step3h_surfaces_zoom.png'), 'Resolution', 300);
savefig(f1, fullfile(figDir,'step3h_tracking.fig'));  savefig(f2, fullfile(figDir,'step3h_surfaces_zoom.fig'));

%% 6. Save
save(fullfile(figDir,'step3h_results.mat'), 'res', 'noise_sd', 'wc', 'KIpsi_final', 'psi_band');
fprintf('\nSaved figures and step3h_results.mat in %s\n', figDir);
cd(base);