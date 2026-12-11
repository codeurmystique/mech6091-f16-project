%% F16_step3_lateral.m
% MECH 6091 F-16 project - Step 3 (design), parts 5 to 7: the LATERAL autopilot.
%   part 5 = yaw damper (inner loop, fixes the Dutch roll)
%   part 6 = roll-angle hold (bank angle)
%   part 7 = heading hold (outer loop: heading error -> bank command)
% Put together with Claude, Dec 9, 2026.
%
% GOAL (plain words): make the F-16 turn to a new heading by itself, with a
% well-damped, coordinated turn. Same layered idea as the longitudinal side
% (Lectures 9 and 10):
%
%   psi_cmd -> [K_psi] -> phi_cmd -> [roll hold] -> aileron  -+
%                                                             |-> [aircraft + servos] -> beta phi p r psi
%   yaw rate r -> [washout] -> [K_r] ---------------> rudder -+
%
% WHY a yaw damper: Step 2d found the bare F-16's Dutch roll damping is
% zeta = 0.123, below the MIL-F-8785C Category A, Level 1 minimum of 0.19.
%
% The script does 6 things:
%   1. builds the lateral plant: A_lat, B_lat (Step 2d) + aileron and rudder
%      servos 20.2/(s+20.2) + heading psi (psi_dot = r, straight-and-level)
%   2. part 5: yaw damper, rudder = K_r * (washed-out r); K_r from fzero so
%      the Dutch roll damping is 0.40; root locus of the rudder loop
%   3. part 6: roll-angle hold, aileron = -K_phi*(phi_cmd - phi) + K_p*p
%      (K_phi = 0.5, K_p = 0.1: fast, almost no overshoot, 5 deg of aileron
%      per 10 deg of bank error); test: 10 deg bank step
%   4. part 7: heading hold, phi_cmd = K_psi*(psi_cmd - psi), K_psi = 2
%      (a 10 deg heading change asks for about 19 deg of bank); test: 10 deg
%      heading step
%   5. checks lateral flying qualities (Dutch roll, roll mode, spiral)
%   6. saves figures and step3_lateral_results.mat (gains, for 3e/3f)
%
% SIGNS (from B_lat, Step 2d): +aileron rolls LEFT, +rudder yaws nose LEFT.
%   To bank right (phi_cmd > phi) the aileron must go NEGATIVE: hence the minus.
%   To resist a yaw rate r > 0 (nose right) the rudder must go POSITIVE (nose left).
% Washout tau_w*s/(tau_w*s + 1), tau_w = 1 s (Lecture 10): the damper reacts to
% CHANGES in yaw rate only, so it does not fight a steady turn.
% Units: angles deg, rates deg/s, surfaces deg.
%
% INPUT : figures\step2d\step2d_results.mat (A_lat, B_lat)
% OUTPUT: figures\step3_lateral\*.png, *.fig, step3_lateral_results.mat

clear; clc; close all;

%% 0. Settings
base   = 'C:\Users\ogech\MATLAB Drive\MECH6091\figures';
outDir = fullfile(base, 'step3_lateral');
if ~exist(outDir, 'dir'), mkdir(outDir); end
zeta_dr = 0.40;          % target Dutch roll damping
Kphi = 0.5;  Kp = 0.1;   % roll-angle hold
Kpsi = 2;                % heading hold
tau_w = 1;  tau = 1/20.2;
r2d = 180/pi;
S = load(fullfile(base,'step2d','step2d_results.mat'), 'A_lat', 'B_lat');
A = S.A_lat;  B = S.B_lat;            % states [beta phi p r] (rad), inputs [aileron rudder] (deg)

%% 1-2. Part 5: yaw damper
ev0 = eig(A);
dr0 = dutch(ev0);
fprintf('Bare aircraft Dutch roll: %s\n', poleStr(dr0));
Kr = fzero(@(k) zetaOf(dutch(eig(buildLat(A,B,k,0,0,0,'phi',tau,tau_w)))) - zeta_dr, [0.05 0.6]);
fprintf('\n===== PART 5: YAW DAMPER =====\nK_r = %.3f deg rudder per deg/s of (washed-out) yaw rate\n', Kr);
[A5] = buildLat(A,B,Kr,0,0,0,'phi',tau,tau_w);
fprintf('Dutch roll with yaw damper: %s\n', poleStr(dutch(eig(A5))));

% root locus of the rudder loop: L(s) = -(washout * r/rudder) (minus: +rudder gives -r)
A0 = buildLat(A,B,0,0,0,0,'phi',tau,tau_w);       % all loops open
Bru = [zeros(5,1); 1/tau; 0; 0];                  % rudder command enters the rudder servo
Gr = ss(A0, Bru, [0 0 0 r2d 0 0 -1 0], 0);        % rudder cmd -> washed-out yaw rate (deg/s)
f1 = figure('Name','Root locus yaw damper');
rlocus(-Gr); hold on; p5 = eig(A5);
plot(real(p5), imag(p5), 'ks', 'MarkerSize', 9, 'LineWidth', 1.5);
xlim([-5 1]); ylim([-4 4]); grid on;
title(sprintf('Yaw damper: root locus, chosen K_r = %.3f (squares)', Kr));

%% 3. Part 6: roll-angle hold, 10 deg bank step
t = linspace(0, 40, 4001);
[A6,B6,C6,D6] = buildLat(A,B,Kr,Kp,Kphi,0,'phi',tau,tau_w);
y6 = lsim(ss(A6,B6,C6,D6), 10*ones(size(t)), t);      % outputs: beta phi p r psi da dr
i6 = stepinfo(y6(:,2), t, 10, 'SettlingTimeThreshold', 0.05);
fprintf('\n===== PART 6: ROLL-ANGLE HOLD (10 deg bank step) =====\n');
fprintf('K_phi = %.3f deg/deg, K_p = %.3f deg/(deg/s)\n', Kphi, Kp);
fprintf('phi: rise %.3f s, overshoot %.3f %%, settling (5%%) %.3f s, final %.3f deg\n', ...
        i6.RiseTime, i6.Overshoot, i6.SettlingTime, y6(end,2));
fprintf('aileron %.3f to %.3f deg (limit +-21.5), rudder %.3f to %.3f deg, beta max %.3f deg\n', ...
        min(y6(:,6)), max(y6(:,6)), min(y6(:,7)), max(y6(:,7)), max(abs(y6(:,1))));

%% 4. Part 7: heading hold, 10 deg heading step
[A7,B7,C7,D7] = buildLat(A,B,Kr,Kp,Kphi,Kpsi,'psi',tau,tau_w);
y7 = lsim(ss(A7,B7,C7,D7), 10*ones(size(t)), t);
i7 = stepinfo(y7(:,5), t, 10, 'SettlingTimeThreshold', 0.05);
fprintf('\n===== PART 7: HEADING HOLD (10 deg heading step) =====\n');
fprintf('K_psi = %.3f deg of bank per deg of heading error\n', Kpsi);
fprintf('psi: rise %.3f s, overshoot %.3f %%, settling (5%%) %.3f s, value at 40 s %.3f deg\n', ...
        i7.RiseTime, i7.Overshoot, i7.SettlingTime, y7(end,5));
fprintf('bank phi max %.3f deg, sideslip beta max %.3f deg (coordinated if small)\n', ...
        max(abs(y7(:,2))), max(abs(y7(:,1))));
fprintf('aileron %.3f to %.3f deg, rudder %.3f to %.3f deg\n', min(y7(:,6)), max(y7(:,6)), min(y7(:,7)), max(y7(:,7)));
ev7 = eig(A7);
fprintf('Closed-loop poles (lambda = xi +- j eta):\n');
for p = ev7(imag(ev7) >= 0).'
    if abs(imag(p)) < 1e-6, fprintf('  real %8.3f (time constant %.3f s)\n', real(p), -1/real(p));
    else, fprintf('  pair %8.3f +- j%.3f (w0 %.3f, zeta %.3f)\n', real(p), imag(p), abs(p), zetaOf(p)); end
end

lbl = {'\beta (deg)','\phi (deg)','p (deg/s)','r (deg/s)','\psi (deg)','\delta_a cmd (deg)','\delta_r cmd (deg)'};
plotLat('Roll hold step', t, y6, lbl, 2, 10, 'Part 6: roll-angle hold, 10 deg bank step');
plotLat('Heading hold step', t, y7, lbl, 5, 10, 'Part 7: heading hold, 10 deg heading step');

%% 5. Lateral flying qualities (MIL-F-8785C, Class IV, Level 1)
d5 = dutch(eig(A5));  rollTau = -1/real(rollMode(eig(A5)));  sp = spiralMode(eig(A5));
fprintf('\n===== LATERAL FLYING QUALITIES (with yaw damper) =====\n');
fprintf('%-34s %10s %10s %10s\n', 'Criterion', 'Bare', 'Damped', 'Cat A limit');
fprintf('%-34s %10.3f %10.3f %10s\n', 'Dutch roll zeta', zetaOf(dr0), zetaOf(d5), '>= 0.19');
fprintf('%-34s %10.3f %10.3f %10s\n', 'Dutch roll zeta*w0 (1/s)', -real(dr0), -real(d5), '>= 0.35');
fprintf('%-34s %10.3f %10.3f %10s\n', 'Dutch roll w0 (rad/s)', abs(dr0), abs(d5), '>= 1.0');
fprintf('%-34s %10.3f %10.3f %10s\n', 'Roll mode time constant (s)', -1/real(rollMode(ev0)), rollTau, '<= 1.0');
fprintf('%-34s %10.3f %10.3f %10s\n', 'Spiral pole (stable if < 0)', real(spiralMode(ev0)), real(sp), 'stable ok');

%% 6. Save
figs = findall(groot, 'Type', 'figure');
for k = 1:numel(figs)
    nm = sprintf('step3_lateral_%s', strrep(figs(k).Name, ' ', '_'));
    exportgraphics(figs(k), fullfile(outDir, [nm '.png']), 'Resolution', 300);
    savefig(figs(k), fullfile(outDir, [nm '.fig']));
end
save(fullfile(outDir, 'step3_lateral_results.mat'), 'Kr','Kp','Kphi','Kpsi','tau_w', ...
     'A5','A6','A7','dr0','d5');
fprintf('\nSaved to %s\n', outDir);

%% ===== Local functions =====
function [Am,Bm,Cm,Dm] = buildLat(A,B,Kr,Kp,Kphi,Kpsi,mode,tau,tau_w)
% States: 1 beta, 2 phi, 3 p, 4 r (rad) | 5 aileron servo, 6 rudder servo (deg)
%         7 washout state w (deg/s) | 8 psi (rad)
% Input: phi_cmd (mode 'phi') or psi_cmd (mode 'psi'), deg
% Outputs: beta, phi, p, r, psi (deg, deg/s), aileron cmd, rudder cmd (deg)
    r2d = 180/pi;  n = 8;
    Am = zeros(n);  Bm = zeros(n,1);
    Am(1:4,1:4) = A;  Am(1:4,5) = B(:,1);  Am(1:4,6) = B(:,2);
    Am(5,5) = -1/tau;  Am(6,6) = -1/tau;
    Am(7,4) = r2d/tau_w;  Am(7,7) = -1/tau_w;       % washout: w_dot = (r_deg - w)/tau_w
    Am(8,4) = 1;                                    % psi_dot = r
    rwo = zeros(1,n);  rwo(4) = r2d;  rwo(7) = -1;   % washed-out r = r_deg - w
    if strcmp(mode,'psi')
        phic = zeros(1,n); phic(8) = -Kpsi*r2d;  phicB = Kpsi;   % phi_cmd = Kpsi*(psi_cmd - psi)
    else
        phic = zeros(1,n); phicB = 1;                            % phi_cmd given directly
    end
    eph = phic;  eph(2) = eph(2) - r2d;                          % phi error (deg)
    da  = -Kphi*eph;  da(3) = da(3) + Kp*r2d;  daB = -Kphi*phicB;
    dr  = Kr*rwo;
    Am(5,:) = Am(5,:) + da/tau;  Bm(5) = daB/tau;
    Am(6,:) = Am(6,:) + dr/tau;
    Cm = [r2d*eye(4) zeros(4,4); zeros(1,7) r2d; da; dr];
    Dm = [zeros(5,1); daB; 0];
end
function p = dutch(ev)                   % complex pair nearest 3 rad/s
    c = ev(imag(ev) > 0.3);
    [~, i] = min(abs(abs(c) - 3)); p = c(i);
end
function p = rollMode(ev)                % fastest real pole slower than the servos
    c = ev(abs(imag(ev)) < 1e-6 & real(ev) < -0.5 & real(ev) > -10);
    [~, i] = min(real(c)); p = c(i);
end
function p = spiralMode(ev)              % slowest nonzero real pole
    c = ev(abs(imag(ev)) < 1e-6 & abs(ev) > 1e-9);
    [~, i] = min(abs(c)); p = c(i);
end
function z = zetaOf(p), z = -real(p)/abs(p); end
function s = poleStr(p)
    s = sprintf('%.3f +- j%.3f (w0 %.3f rad/s, zeta %.3f)', real(p), imag(p), abs(p), zetaOf(p));
end
function plotLat(figName, t, y, lbl, k, target, ttl)
    figure('Name', figName, 'Units','normalized', 'OuterPosition',[0.1 0.05 0.6 0.9]);
    tiledlayout(4, 2, 'TileSpacing', 'compact');
    for i = 1:7
        nexttile; plot(t, y(:,i), 'LineWidth', 1.2); grid on; ylabel(lbl{i});
        if i == k, hold on; plot(t, target*ones(size(t)), 'k--'); end
        if i >= 6, xlabel('Time (s)'); end
    end
    sgtitle(ttl);
end
