%% F16_step3_pitchHold.m
% MECH 6091 F-16 project - Step 3 (design), part 2: pitch-attitude hold autopilot.
% Put together with Claude, Dec 3, 2026.
%
% GOAL (plain words): make the F-16 go to, and stay at, a pitch angle the
% pilot chooses (here: 5 deg nose-up more than trim) without the pilot
% touching the stick. This is the first OUTER loop. It sits on top of the
% pitch SAS from part 1 (the INNER loop), as in Lecture 9:
%
%   theta_cmd --> (+) --> [PI controller] --> de_pilot --> [aircraft + servo + pitch SAS] --> theta
%                  ^ -                                                                    |
%                  |_____________________ pitch attitude gyro (gain 1) ___________________|
%
% The script does 6 things:
%   1. rebuilds the aircraft + servo + pitch SAS (part 1 gains K_alpha, K_q)
%   2. draws the root locus of the theta loop with a P controller only
%   3. picks the PI gains: K_I = 0.3*K_P, and K_P so the fast pole pair has
%      damping ratio 0.40 (stays above the 0.35 Level 1 short-period limit)
%   4. prints the closed-loop poles (lambda = xi +- j eta)
%   5. simulates a 5 deg theta_cmd step: theta, alpha, q, V and elevator;
%      also P-only, to show why the integral (I) part is needed
%   6. saves the figures and step3_pitchHold_results.mat
%
% SIGN: +elevator pitches the nose DOWN, so to RAISE theta the controller
% must send a NEGATIVE elevator:  de_pilot = -(K_P*e + K_I*integral(e)),
% e = theta_cmd - theta (deg). The SAS then adds K_alpha*alpha + K_q*q.
% Units: angles in deg, rates in deg/s, V in ft/s, elevator in deg.
%
% INPUT : step2d_results.mat (A_lon, B_lon) and step3_pitchSAS_results.mat (Ka, Kq)
% OUTPUT: figures\step3_pitchHold\*.png, *.fig, step3_pitchHold_results.mat

clear; clc; close all;

%% 0. Settings
base    = 'C:\Users\ogech\MATLAB Drive\MECH6091\figures';
outDir  = fullfile(base, 'step3_pitchHold');
theta_step = 5;      % deg, commanded change in pitch angle
zeta_fast  = 0.40;   % target damping of the fast closed-loop pole pair
ratio_I    = 0.3;    % K_I = ratio_I * K_P  (integral zero at s = -0.3)
tau_servo  = 1/20.2; % s, elevator actuator 20.2/(s+20.2)
if ~exist(outDir, 'dir'), mkdir(outDir); end
r2d = 180/pi;

S1 = load(fullfile(base, 'step2d', 'step2d_results.mat'), 'A_lon', 'B_lon');
S2 = load(fullfile(base, 'step3_pitchSAS', 'step3_pitchSAS_results.mat'), 'Ka', 'Kq');
Ka = S2.Ka;  Kq = S2.Kq;

%% 1. Aircraft + servo + pitch SAS, outputs [alpha; q; theta; V]
% States of the aircraft: x = [V (ft/s); alpha (rad); theta (rad); q (rad/s)]
Cy  = [0 r2d 0 0;       % alpha (deg)
       0 0 0 r2d;       % q (deg/s)
       0 0 r2d 0;       % theta (deg)
       1 0 0 0];        % V (ft/s)
air   = ss(S1.A_lon, S1.B_lon(:,2), Cy, zeros(4,1));
servo = ss(tf(1, [tau_servo 1]));
G     = air * servo;                          % input: elevator command (deg)
Ksas  = [Ka Kq 0 0];                          % SAS uses alpha and q only
Ksas_x = Ksas*G.C;                            % SAS elevator part, written on the states
Asas  = G.A + G.B*Ksas*G.C;                   % inner loop closed
SAS   = ss(Asas, G.B, G.C, G.D);              % input: de_pilot (deg)
SAS.InputName = {'de_pilot'};  SAS.OutputName = {'alpha','q','theta','V'};
fprintf('Inner loop (part 1): K_alpha = %.3f, K_q = %.3f\n', Ka, Kq);

%% 2. Root locus of the theta loop with P only
% Loop: de_pilot = -K_P*(theta_cmd - theta)  ->  1 + K_P*L(s) = 0 with L = -theta/de_pilot
L_theta = -SAS(3,1);
f1 = figure('Name','Root locus theta loop');
rlocus(L_theta); xlim([-6 1]); ylim([-6 6]); grid on;
title('Pitch-attitude loop (P only): root locus of -\theta/\delta_{e,pilot}');

%% 3. PI gains: K_P from fzero so the fast pair has zeta = zeta_fast
KP = fzero(@(k) zetaOf(fastPair(closePI(SAS, k, ratio_I*k, Ksas_x))) - zeta_fast, [0.3 1.5]);
KI = ratio_I * KP;
fprintf('\nPI controller: K_P = %.3f deg/deg, K_I = %.3f (deg/s)/deg\n', KP, KI);

%% 4. Closed-loop poles
[Acl, Bcl, Ccl, Dcl] = closePI(SAS, KP, KI, Ksas_x);
ev = eig(Acl);
fprintf('\n===== CLOSED-LOOP POLES (lambda = xi +- j eta) =====\n');
for p = ev(imag(ev) >= 0).'
    if abs(imag(p)) < 1e-6
        fprintf('real   %8.3f   (time constant %.3f s)\n', real(p), -1/real(p));
    else
        fprintf('pair   %8.3f +- j%.3f   (w0 %.3f rad/s, zeta %.3f)\n', ...
                real(p), imag(p), abs(p), zetaOf(p));
    end
end

%% 5. 5 deg step in theta_cmd
t = linspace(0, 30, 3001);
u = theta_step * ones(size(t));
CL = ss(Acl, Bcl, Ccl, Dcl);        % outputs: alpha, q, theta, V, de_total
y  = lsim(CL, u, t);
[AclP, BclP, CclP, DclP] = closePI(SAS, KP, 0, Ksas_x);
yP = lsim(ss(AclP, BclP, CclP, DclP), u, t);   % same K_P, no integral

info = stepinfo(y(:,3), t, theta_step, 'SettlingTimeThreshold', 0.05);
fprintf('\n===== 5 deg STEP: PERFORMANCE =====\n');
fprintf('Rise time (10-90%%)        %.3f s\n', info.RiseTime);
fprintf('Overshoot                  %.3f %%\n', info.Overshoot);
fprintf('Settling time (5%%)         %.3f s\n', info.SettlingTime);
fprintf('theta at 10 s: PI %.3f deg, P only %.3f deg\n', y(1001,3), yP(1001,3));
fprintf('theta at 30 s: PI %.3f deg, P only %.3f deg\n', y(end,3), yP(end,3));
fprintf('Elevator: min %.3f, max %.3f deg (limit +-25)\n', min(y(:,5)), max(y(:,5)));
fprintf('Speed change at 30 s: %.3f ft/s (no throttle loop yet)\n', y(end,4));

f2 = figure('Name','Pitch hold step response', 'Position', [100 100 800 800]);
subplot(4,1,1); plot(t, u, 'k--', t, y(:,3), t, yP(:,3), 'LineWidth', 1.2); grid on;
ylabel('\Delta\theta (deg)'); legend('Command','PI','P only','Location','southeast');
title(sprintf('Pitch-attitude hold: %d deg step (K_P = %.3f, K_I = %.3f)', theta_step, KP, KI));
subplot(4,1,2); plot(t, y(:,1), t, y(:,2), 'LineWidth', 1.2); grid on;
ylabel('deg, deg/s'); legend('\Delta\alpha','\Deltaq','Location','northeast');
subplot(4,1,3); plot(t, y(:,5), 'LineWidth', 1.2); grid on; ylabel('\Delta\delta_e (deg)');
subplot(4,1,4); plot(t, y(:,4), 'LineWidth', 1.2); grid on;
ylabel('\DeltaV (ft/s)'); xlabel('Time (s)');

%% 6. Save
figs = findall(groot, 'Type', 'figure');
for k = 1:numel(figs)
    nm = sprintf('step3_pitchHold_%s', strrep(figs(k).Name, ' ', '_'));
    exportgraphics(figs(k), fullfile(outDir, [nm '.png']), 'Resolution', 300);
    savefig(figs(k), fullfile(outDir, [nm '.fig']));
end
save(fullfile(outDir, 'step3_pitchHold_results.mat'), 'Ka', 'Kq', 'KP', 'KI', ...
     'SAS', 'Acl', 'Bcl', 'Ccl', 'Dcl', 'ev');
fprintf('\nSaved to %s\n', outDir);

%% ===== Local functions =====
function [Acl, Bcl, Ccl, Dcl] = closePI(SAS, KP, KI, Ksas_x)
% Adds the integrator state xi (xi_dot = e = theta_cmd - theta) and closes
% de_pilot = -(KP*e + KI*xi). Input: theta_cmd.
% Outputs: alpha, q, theta, V, and the total elevator command
%   de = de_pilot + K_alpha*alpha + K_q*q = (KP*Cth + Ksas_x)*x - KI*xi - KP*theta_cmd
    A = SAS.A; B = SAS.B; C = SAS.C;
    Cth = C(3,:);
    Acl = [A + B*KP*Cth, -B*KI;
           -Cth,          0   ];
    Bcl = [-B*KP; 1];
    Ccl = [C, zeros(4,1);
           KP*Cth + Ksas_x, -KI];
    Dcl = [zeros(4,1); -KP];
end
function p = fastPair(Acl)                    % complex pair with largest |lambda| < 15
    ev = eig(Acl);
    c  = ev(imag(ev) > 1e-3 & abs(ev) < 15);
    [~, i] = max(abs(c)); p = c(i);
end
function z = zetaOf(p), z = -real(p)/abs(p); end
