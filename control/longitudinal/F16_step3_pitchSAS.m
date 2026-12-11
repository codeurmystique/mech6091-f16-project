%% F16_step3_pitchSAS.m
% MECH 6091 F-16 project - Step 3 (design), part 1: longitudinal stability augmentation
% system (pitch SAS) with angle-of-attack (alpha) and pitch-rate (q) feedback.
% Put together with Claude, Nov 29, 2026.
%
% WHY: Step 2d showed the bare F-16 fails MIL-F-8785C Category A on CAP
% (0.106 < 0.28). CAP = w0_sp^2 / (n/alpha), and n/alpha = 17.554 g/rad is
% fixed by the aerodynamics, so the short-period natural frequency w0_sp
% must rise from 1.365 to at least sqrt(0.28*17.554) = 2.217 rad/s.
%   - alpha feedback adds "stiffness": raises w0_sp (but lowers damping)
%   - q feedback adds damping: brings zeta back into range
% Design order (Lecture 9/10 recipe, root locus from AERO 371 Ch. 9):
%   loop 1: alpha -> elevator, choose K_alpha for w0_sp = target
%   loop 2: q -> elevator (on the alpha-augmented aircraft), choose K_q
%           for zeta_sp = target
% Then check flying qualities and compare step responses.
%
% INPUT : step2d_results.mat (A_lon, B_lon, n_alpha) from the Step 2d script.
%         No professor file is used here.
% OUTPUT: figures and step3_pitchSAS_results.mat in figures\step3_pitchSAS
%
% Symbols (said as): alpha = angle of attack; q = pitch rate; theta = pitch
% angle; zeta ("zeta") = damping ratio; w0 ("omega-nought") = undamped
% natural frequency; lambda = xi +- j*eta = a pole (xi real part, eta
% imaginary part), as in Prof. Zhang's Lecture 7.
%
% SIGN CONVENTION: in this model +elevator (trailing edge down) pitches the
% nose DOWN. To resist a rise in alpha or q, the elevator must move
% positively when alpha or q rise:   delta_e = delta_e_pilot + K_alpha*alpha + K_q*q
% with K_alpha, K_q > 0. In the root-locus form 1 + K*L(s) = 0 this means
% L(s) = -G(s). (Prof. Zhang's L10 F-16 pitch damper writes K = -30 because
% his loop subtracts the feedback: same physical direction.)
%
% Units: alpha and q fed back in deg and deg/s; elevator in deg, so the
% gains are deg/deg and deg/(deg/s).

clear; clc; close all;

%% 0. Settings
inFile  = 'C:\Users\ogech\MATLAB Drive\MECH6091\figures\step2d\step2d_results.mat';
outDir  = 'C:\Users\ogech\MATLAB Drive\MECH6091\figures\step3_pitchSAS';
w0_target   = 3.0;    % rad/s, target short-period natural frequency (CAP about 0.51)
zeta_target = 0.70;   % target short-period damping ratio (middle of 0.35-1.3)
tau_servo   = 1/20.2; % s, elevator actuator of the course model: 20.2/(s+20.2)
if ~exist(outDir, 'dir'), mkdir(outDir); end

S = load(inFile, 'A_lon', 'B_lon', 'n_alpha');
A_lon = S.A_lon;  B_lon = S.B_lon;  n_alpha = S.n_alpha;
r2d = 180/pi;

%% 1. Plant = elevator servo + longitudinal aircraft
% Aircraft states x = [V (ft/s); alpha (rad); theta (rad); q (rad/s)],
% input = elevator (deg). Outputs: alpha (deg), q (deg/s).
C_aq  = [0 r2d 0 0;      % alpha in deg
         0 0 0 r2d];     % q in deg/s
air   = ss(A_lon, B_lon(:,2), C_aq, zeros(2,1));
servo = ss(tf(1, [tau_servo 1]));          % 20.2/(s+20.2), DC gain 1
G     = air * servo;                       % input: elevator command (deg)
G.InputName  = {'de_cmd'};
G.OutputName = {'alpha_deg','q_degps'};
% Sensors (alpha vane, pitch-rate gyro) are modelled as gain 1 (L10: they
% are much faster than the aircraft).

fprintf('===== OPEN LOOP (aircraft + servo) =====\n');
sp0 = shortPeriod(eig(G.A));
fprintf('Short period: w0 = %.3f rad/s, zeta = %.3f, CAP = %.3f\n', ...
        abs(sp0), -real(sp0)/abs(sp0), abs(sp0)^2/n_alpha);

%% 2. Loop 1: alpha feedback (raise w0_sp)
G_alpha = G(1,1);                                          % alpha/de_cmd
Ka = fzero(@(k) abs(shortPeriod(closeLoop(G,[k 0]))) - w0_target, [0.01 2]);
A1 = G.A + G.B*[Ka 0]*G.C;                                 % alpha loop closed
sp1 = shortPeriod(eig(A1));
fprintf('\n===== LOOP 1: alpha feedback =====\n');
fprintf('K_alpha = %.3f deg/deg -> w0_sp = %.3f rad/s, zeta_sp = %.3f\n', ...
        Ka, abs(sp1), -real(sp1)/abs(sp1));

f1 = figure('Name','Root locus alpha loop');
rlocus(-G_alpha); hold on;
p1 = eig(A1); plot(real(p1), imag(p1), 'ks', 'MarkerSize', 9, 'LineWidth', 1.5);
xlim([-6 1]); ylim([-5 5]); grid on;
title(sprintf('Loop 1: \\alpha feedback, chosen K_\\alpha = %.3f (squares)', Ka));

%% 3. Loop 2: q feedback on the alpha-augmented aircraft (set zeta_sp)
G1   = ss(A1, G.B, G.C, G.D);          % aircraft + servo + alpha loop
G1_q = G1(2,1);                         % q/de_cmd with alpha loop closed
Kq = fzero(@(k) zetaOf(shortPeriod(closeLoop(G,[Ka k]))) - zeta_target, [0 0.5]);
A2  = G.A + G.B*[Ka Kq]*G.C;            % both loops closed = SAS
sp2 = shortPeriod(eig(A2));
fprintf('\n===== LOOP 2: q feedback =====\n');
fprintf('K_q = %.3f deg/(deg/s) -> w0_sp = %.3f rad/s, zeta_sp = %.3f\n', ...
        Kq, abs(sp2), zetaOf(sp2));

f2 = figure('Name','Root locus q loop');
rlocus(-G1_q); hold on;
p2 = eig(A2); plot(real(p2), imag(p2), 'ks', 'MarkerSize', 9, 'LineWidth', 1.5);
xlim([-6 1]); ylim([-5 5]); grid on;
title(sprintf('Loop 2: q feedback, chosen K_q = %.3f (squares)', Kq));

%% 4. Modes and flying qualities: before vs after
ev0 = eig(G.A);  ev2 = eig(A2);
ph0 = phugoid(ev0);  ph2 = phugoid(ev2);
fprintf('\n===== MODES (lambda = xi +- j eta) =====\n');
fprintf('%-14s %-24s %-24s\n', 'Mode', 'Bare aircraft', 'With pitch SAS');
fprintf('%-14s %-24s %-24s\n', 'Short period', poleStr(sp0), poleStr(sp2));
fprintf('%-14s %-24s %-24s\n', 'Phugoid',      poleStr(ph0), poleStr(ph2));

CAP0 = abs(sp0)^2/n_alpha;  CAP2 = abs(sp2)^2/n_alpha;
fprintf('\n===== FLYING QUALITIES (Level 1, Class IV) =====\n');
fprintf('%-26s %8s %8s %9s %9s\n','Criterion','Bare','SAS','A bare/SAS','B bare/SAS');
fqRow('Short-period zeta', zetaOf(sp0), zetaOf(sp2), @(z) z>=0.35 && z<=1.3, @(z) z>=0.3 && z<=2.0);
fqRow('CAP (1/s^2 per g)', CAP0, CAP2, @(c) c>=0.28 && c<=3.6, @(c) c>=0.085 && c<=3.6);
fqRow('Phugoid zeta', zetaOf(ph0), zetaOf(ph2), @(z) z>0.04, @(z) z>0.04);

%% 5. Step responses: pilot pulls back 1 deg of elevator (de_pilot = -1 deg)
% With feedback, the same stick input gives a smaller, faster, well-damped
% response (the SAS trades some sensitivity for good handling; the
% autopilots (Step 3 design, parts 2-4) supply the command scaling).
sysBare = ss(G.A, G.B, G.C, G.D);
sysSAS  = ss(A2,  G.B, G.C, G.D);
t = linspace(0, 10, 2001);
yB = lsim(sysBare, -ones(size(t)), t);
yS = lsim(sysSAS,  -ones(size(t)), t);
f3 = figure('Name','Step bare vs SAS');
subplot(2,1,1); plot(t, yB(:,1), t, yS(:,1), 'LineWidth', 1.2); grid on;
ylabel('\Delta\alpha (deg)'); legend('Bare aircraft','With pitch SAS','Location','best');
title('Response to a -1 deg elevator step (nose-up), linear model');
subplot(2,1,2); plot(t, yB(:,2), t, yS(:,2), 'LineWidth', 1.2); grid on;
ylabel('\Deltaq (deg/s)'); xlabel('Time (s)');

% Shape comparison: each response divided by its own final value
f4 = figure('Name','Normalized alpha response');
plot(t, yB(:,1)/yB(end,1), t, yS(:,1)/yS(end,1), 'LineWidth', 1.2); grid on;
xlabel('Time (s)'); ylabel('\Delta\alpha / final value');
legend('Bare aircraft','With pitch SAS','Location','best');
title('Angle-of-attack response shape (normalized)');

%% 6. Save figures and results
figs = findall(groot, 'Type', 'figure');
for k = 1:numel(figs)
    base = sprintf('step3_pitchSAS_%s', strrep(figs(k).Name, ' ', '_'));
    exportgraphics(figs(k), fullfile(outDir, [base '.png']), 'Resolution', 300);
    savefig(figs(k), fullfile(outDir, [base '.fig']));
end
save(fullfile(outDir, 'step3_pitchSAS_results.mat'), 'Ka', 'Kq', 'A2', 'G', 'sysSAS', ...
     'sp0', 'sp2', 'ph0', 'ph2', 'CAP0', 'CAP2', 'w0_target', 'zeta_target');
fprintf('\nSaved figures and step3_pitchSAS_results.mat to %s\n', outDir);

%% ===== Local functions =====
function Acl = closeLoop(G, K)          % eigenvalues with de_cmd = K*[alpha; q]
    Acl = eig(G.A + G.B*K*G.C);
end
function p = shortPeriod(ev)            % complex pole, 0.5 < |lambda| < 15
    c = ev(imag(ev) > 1e-6 & abs(ev) > 0.5 & abs(ev) < 15);
    if isempty(c), p = NaN; else, [~, i] = max(abs(c)); p = c(i); end
end
function p = phugoid(ev)                % slowest complex pole
    c = ev(imag(ev) > 1e-6);
    [~, i] = min(abs(c)); p = c(i);
end
function z = zetaOf(p), z = -real(p)/abs(p); end
function s = poleStr(p)
    s = sprintf('%.3f +- j%.3f (w0 %.3f, zeta %.3f)', real(p), imag(p), abs(p), zetaOf(p));
end
function fqRow(name, v0, v2, okA, okB)
    pf = {'FAIL','PASS'};
    fprintf('%-26s %8.3f %8.3f %4s/%-4s %4s/%-4s\n', name, v0, v2, ...
        pf{okA(v0)+1}, pf{okA(v2)+1}, pf{okB(v0)+1}, pf{okB(v2)+1});
end
