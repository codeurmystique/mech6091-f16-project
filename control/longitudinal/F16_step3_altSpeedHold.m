%% F16_step3_altSpeedHold.m
% MECH 6091 F-16 project - Step 3 (design), parts 3 and 4:
%   part 3 = altitude hold, part 4 = speed hold (autothrottle).
% Put together with Claude, Dec 9, 2026.
%
% GOAL (plain words): the pilot dials in a new altitude or a new speed and
% the F-16 goes there by itself and stays there. Both are OUTER loops built
% on what we already have (Lecture 9):
%
%   h_cmd -> [K_h] -> theta_cmd -> [pitch hold PI] -> [pitch SAS + aircraft] -> h
%   V_cmd -> [PI on speed] -> thrust ------------------------^             -> V
%
% Why both together: in part 2 the speed kept falling (about -67 ft/s in
% 30 s) because nothing moved the throttle. The speed hold (part 4) fixes
% that, and the altitude hold (part 3) needs it: climbing with fixed thrust
% bleeds off speed.
%
% The script does 6 things:
%   1. builds the full linear longitudinal loop: aircraft (A_lon, B_lon) +
%      elevator servo + pitch SAS (part 1) + pitch hold (part 2) + altitude
%      state h + the two new loops (8 states in total)
%   2. sets the gains:
%        speed hold: thrust = K_V*(V_cmd - V) + K_IV*integral(V_cmd - V)
%                    K_V = 200 lb/(ft/s), K_IV = 20 lb/(ft/s)/s
%        altitude hold: theta_cmd = K_h*(h_cmd - h), K_h = 0.02 deg/ft
%        (no integral needed: altitude is already the integral of climb
%         rate, h_dot = V0*(theta - alpha), so the error goes to zero anyway)
%   3. prints the closed-loop poles (lambda = xi +- j eta)
%   4. test A: 330 ft (100 m) altitude step, speed command unchanged
%   5. test B: 33 ft/s (10 m/s) speed step, altitude command unchanged
%   6. saves the figures and step3_altSpeed_results.mat (all gains, for 3e/3f)
%
% SIGNS: +elevator = nose down (so the pitch loop sends negative elevator to
% climb); +thrust = speed up. Linearized climb rate at level trim (gamma0 = 0):
%   h_dot = V0*(theta - alpha)   [ft/s, angles in rad]
% Units: h in ft, V in ft/s, angles in deg, thrust in lb.
%
% INPUT : step2d_results.mat, step3_pitchSAS_results.mat, step3_pitchHold_results.mat
% OUTPUT: figures\step3_altSpeed\*.png, *.fig, step3_altSpeed_results.mat

clear; clc; close all;

%% 0. Settings
base   = 'C:\Users\ogech\MATLAB Drive\MECH6091\figures';
outDir = fullfile(base, 'step3_altSpeed');
if ~exist(outDir, 'dir'), mkdir(outDir); end
V0  = 600;           % ft/s, trim speed (Step 0/2d trim: 10,000 ft, 600 ft/s)
tau = 1/20.2;        % s, elevator servo
KV  = 200;  KIV = 20;      % speed hold gains
Kh  = 0.02;                % altitude hold gain, deg of theta per ft
h_step = 330;  V_step = 33;
r2d = 180/pi;

S1 = load(fullfile(base,'step2d','step2d_results.mat'), 'A_lon','B_lon');
S2 = load(fullfile(base,'step3_pitchSAS','step3_pitchSAS_results.mat'), 'Ka','Kq');
S3 = load(fullfile(base,'step3_pitchHold','step3_pitchHold_results.mat'), 'KP','KI');
A = S1.A_lon;  B = S1.B_lon;      % columns of B: [thrust (lb), elevator (deg)]
Ka = S2.Ka; Kq = S2.Kq; KP = S3.KP; KI = S3.KI;
fprintf('Gains: K_alpha %.3f, K_q %.3f | K_P %.3f, K_I %.3f | K_V %.3f, K_IV %.3f | K_h %.3f\n', ...
        Ka, Kq, KP, KI, KV, KIV, Kh);

%% 1. Full closed loop, written out state by state
% States: 1 V, 2 alpha, 3 theta, 4 q (aircraft, rad), 5 servo output de (deg),
%         6 h (ft), 7 xi_theta (integral of pitch error), 8 xi_V (integral of speed error)
% Inputs: h_cmd (ft), V_cmd (ft/s)
n = 8;  Am = zeros(n);  Bm = zeros(n,2);
Am(1:4,1:4) = A;   Am(1:4,5) = B(:,2);          % aircraft driven by servo output
Am(5,5) = -1/tau;                               % servo: de_dot = (de_cmd - de)/tau
Am(6,2) = -V0;  Am(6,3) = V0;                   % h_dot = V0*(theta - alpha)

% theta_cmd (deg) = Kh*(h_cmd - h)  -> written as a row on states + input
thc   = zeros(1,n); thc(6) = -Kh;  thc_B = [Kh 0];
% pitch error e_theta = theta_cmd - theta(deg)
eth   = thc;  eth(3) = eth(3) - r2d;  eth_B = thc_B;
% elevator command = -(KP*e_theta + KI*xi_theta) + Ka*alpha(deg) + Kq*q(deg/s)
de    = -KP*eth;  de(7) = de(7) - KI;  de(2) = de(2) + Ka*r2d;  de(4) = de(4) + Kq*r2d;
de_B  = -KP*eth_B;
Am(5,:) = Am(5,:) + de/tau;   Bm(5,:) = Bm(5,:) + de_B/tau;
Am(7,:) = eth;                Bm(7,:) = eth_B;          % xi_theta_dot = e_theta
% thrust (lb) = KV*(V_cmd - V) + KIV*xi_V
Th    = zeros(1,n); Th(1) = -KV; Th(8) = KIV;  Th_B = [0 KV];
Am(1:4,:) = Am(1:4,:) + B(:,1)*Th;   Bm(1:4,:) = Bm(1:4,:) + B(:,1)*Th_B;
Am(8,1) = -1;  Bm(8,2) = 1;                             % xi_V_dot = V_cmd - V

% Outputs: h, V, theta(deg), alpha(deg), elevator cmd (deg), thrust (lb)
Cm = [zeros(1,5) 1 0 0;
      1 zeros(1,7);
      0 0 r2d zeros(1,5);
      0 r2d zeros(1,6);
      de;
      Th];
Dm = [0 0; 0 0; 0 0; 0 0; de_B; Th_B];
CL = ss(Am, Bm, Cm, Dm);
CL.InputName  = {'h_cmd','V_cmd'};
CL.OutputName = {'h','V','theta','alpha','de','thrust'};

%% 2-3. Closed-loop poles
ev = eig(CL.A);
fprintf('\n===== CLOSED-LOOP POLES (lambda = xi +- j eta) =====\n');
for p = ev(imag(ev) >= 0).'
    if abs(imag(p)) < 1e-6
        fprintf('real   %8.3f   (time constant %.3f s)\n', real(p), -1/real(p));
    else
        fprintf('pair   %8.3f +- j%.3f   (w0 %.3f rad/s, zeta %.3f)\n', ...
                real(p), imag(p), abs(p), -real(p)/abs(p));
    end
end
fprintf('All poles in the left half-plane: %s\n', mat2str(all(real(ev) < 0)));

%% 4-5. Tests
t = linspace(0, 60, 6001);
uA = [h_step*ones(size(t)); zeros(size(t))].';   % altitude step
uB = [zeros(size(t)); V_step*ones(size(t))].';   % speed step
yA = lsim(CL, uA, t);
yB = lsim(CL, uB, t);

report('A: 330 ft altitude step', t, yA, 1, h_step);
report('B: 33 ft/s speed step',   t, yB, 2, V_step);

labels = {'\Deltah (ft)','\DeltaV (ft/s)','\Delta\theta (deg)','\Delta\alpha (deg)', ...
          '\Delta\delta_e (deg)','\DeltaT (lb)'};
plotTest('Altitude step', t, yA, labels, 1, h_step, ...
         sprintf('Altitude hold: %d ft step (K_h = %.3f deg/ft)', h_step, Kh));
plotTest('Speed step', t, yB, labels, 2, V_step, ...
         sprintf('Speed hold: %d ft/s step (K_V = %.0f, K_{IV} = %.0f)', V_step, KV, KIV));

%% 6. Save
figs = findall(groot, 'Type', 'figure');
for k = 1:numel(figs)
    nm = sprintf('step3_altSpeed_%s', strrep(figs(k).Name, ' ', '_'));
    exportgraphics(figs(k), fullfile(outDir, [nm '.png']), 'Resolution', 300);
    savefig(figs(k), fullfile(outDir, [nm '.fig']));
end
save(fullfile(outDir, 'step3_altSpeed_results.mat'), 'Ka','Kq','KP','KI','KV','KIV','Kh', ...
     'V0','CL','ev');
fprintf('\nSaved to %s\n', outDir);

%% ===== Local functions =====
function report(name, t, y, k, target)
    info = stepinfo(y(:,k), t, target, 'SettlingTimeThreshold', 0.05);
    fprintf('\n===== TEST %s =====\n', name);
    fprintf('Rise time (10-90%%)      %.3f s\n', info.RiseTime);
    fprintf('Overshoot               %.3f %%\n', info.Overshoot);
    fprintf('Settling time (5%%)      %.3f s\n', info.SettlingTime);
    fprintf('Final value at 60 s     %.3f (target %.3f)\n', y(end,k), target);
    fprintf('h range   %8.3f to %8.3f ft\n',   min(y(:,1)), max(y(:,1)));
    fprintf('V range   %8.3f to %8.3f ft/s\n', min(y(:,2)), max(y(:,2)));
    fprintf('theta     %8.3f to %8.3f deg\n',  min(y(:,3)), max(y(:,3)));
    fprintf('elevator  %8.3f to %8.3f deg (limit +-25)\n', min(y(:,5)), max(y(:,5)));
    fprintf('thrust    %8.3f to %8.3f lb (change from trim)\n', min(y(:,6)), max(y(:,6)));
end
function plotTest(figName, t, y, labels, k, target, ttl)
    figure('Name', figName, 'Units', 'normalized', 'OuterPosition', [0.1 0.05 0.6 0.9]);
    tiledlayout(3, 2, 'TileSpacing', 'compact');
    for i = 1:6
        nexttile; plot(t, y(:,i), 'LineWidth', 1.2); grid on; ylabel(labels{i});
        if i == k, hold on; plot(t, target*ones(size(t)), 'k--'); end
        if i >= 5, xlabel('Time (s)'); end
    end
    sgtitle(ttl);
end
