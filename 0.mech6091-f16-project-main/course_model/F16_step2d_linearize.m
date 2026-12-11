%% F16_step2d_linearize.m
% MECH 6091 F-16 project - Step 2d: trim, linearize, open-loop modes,
% flying-quality check (MIL-F-8785C), figures.
%
% Uses the course model (Russell 2003 package): nlplant.mexw64 and trimfun.m.
% Replaces the old FindF16Dynamics.m, which no longer runs in modern MATLAB.
%
% Symbols used below (and how to say them):
%   alpha (al-fa)   = angle of attack, angle between wing and oncoming air
%   theta (thee-ta) = pitch angle, nose angle above the horizon
%   q               = pitch rate, how fast the nose rotates up/down
%   beta (bay-ta)   = sideslip angle;  phi (fye) = roll (bank) angle
%   p, r            = roll rate, yaw rate
%   zeta (zay-ta)   = damping ratio: 0 = wobbles forever, 1 = no overshoot
%   wn (omega-n)    = natural frequency, how fast a mode wobbles (rad/s)
%
% Units: ft, lb, slug; state angles in rad, rates in rad/s;
% control surfaces in DEGREES (as in nlplant). So B columns for the
% surfaces are "per degree". MATLAB keeps full precision internally;
% only the printed values are rounded.

clear; clc; close all;

%% 0. Settings - change only these lines
scriptDir = fileparts(mfilename('fullpath'));
pkgDir     = fileparts(mfilename('fullpath'));  % folder containing this script
projectDir = fileparts(pkgDir);                 % parent of course_model
outDir     = fullfile(projectDir, 'figures', 'step2d');
fidelity = 1;        % 1 = HIFI (our choice), 0 = LOFI
alt_ft   = 10000;    % altitude (ft)
vel_fps  = 600;      % airspeed (ft/s)

if fidelity == 1, modelName = 'HIFI'; else, modelName = 'LOFI'; end
cd(pkgDir);                                   % nlplant reads its .dat tables from here
if ~exist(outDir, 'dir'), mkdir(outDir); end

%% 1. Trim: steady wings-level flight (same cost function as the course, trimfun.m)
global altitude velocity fi_flag_Simulink
global phi psi p q r phi_weight theta_weight psi_weight
altitude = alt_ft;  velocity = vel_fps;  fi_flag_Simulink = fidelity;
phi = 0; psi = 0; p = 0; q = 0; r = 0;
phi_weight = 10; theta_weight = 10; psi_weight = 10;

% First guess [thrust lb; elevator deg; alpha rad; aileron deg; rudder deg], as in runF16Sim
UX   = [5000; -0.09; 8.49*pi/180; 0.01; -0.01];
opts = optimset('TolFun',1e-10,'TolX',1e-10,'MaxFunEvals',5e4,'MaxIter',1e4,'Display','off');
prevCost = Inf;
for k = 1:10                                  % repeat until the cost stops shrinking
    [UX, cost] = fminsearch(@trimfun, UX, opts);
    fprintf('Trim round %d: cost = %.4e\n', k, cost);
    if prevCost - cost <= 1e-12*max(1, prevCost), break; end
    prevCost = cost;
end
[cost, ~, xu] = trimfun(UX);                  % xu = 18 values: 12 states + controls + LEF + flag
out0 = nlplant(xu);

fprintf('\n===== TRIM (%s, %.0f ft, %.0f ft/s) =====\n', modelName, alt_ft, vel_fps);
fprintf('Mach number             : %.3f\n', out0(16));
fprintf('Dynamic pressure qbar   : %.3f lb/ft^2\n', out0(17));
fprintf('Angle of attack alpha   : %.3f deg  (= pitch angle theta, level flight)\n', xu(8)*180/pi);
fprintf('Thrust                  : %.3f lb\n', xu(13));
fprintf('Elevator                : %.3f deg\n', xu(14));
fprintf('Aileron                 : %.3f deg\n', xu(15));
fprintf('Rudder                  : %.3f deg\n', xu(16));
fprintf('Leading-edge flap (LEF) : %.3f deg\n', xu(17));
fprintf('Trim cost (residual)    : %.4e\n', cost);

%% 2. Linearize: numerical stability derivatives by central differences
% A(i,j) = d(xdot_i)/d(x_j) and B(i,k) = d(xdot_i)/d(u_k), at trim.
% Each column: nudge one state (or control) up and down a tiny bit,
% see how all 12 rates change, divide by the size of the nudge.
% The leading-edge flap is held at its trim value.
nx   = 12;
uIdx = [13 14 15 16];                          % thrust, elevator, aileron, rudder inside xu
A = zeros(nx);  B = zeros(nx, 4);
for j = 1:nx
    h = 1e-6*max(1, abs(xu(j)));
    A(:, j) = centralDiff(xu, j, h, 1:nx);
end
uStep = [1 1e-3 1e-3 1e-3];                    % 1 lb of thrust; 0.001 deg for the surfaces
for k = 1:4
    B(:, k) = centralDiff(xu, uIdx(k), uStep(k), 1:nx);
end

% State numbers in xu: 3 alt, 4 phi, 5 theta, 7 V, 8 alpha, 9 beta, 10 p, 11 q, 12 r
iLon = [7 8 5 11];    lonNames = {'V','alpha','theta','q'};
iLat = [9 4 10 12];   latNames = {'beta','phi','p','r'};
A_lon = A(iLon, iLon);   B_lon = B(iLon, [1 2]);   % inputs: thrust (lb), elevator (deg)
A_lat = A(iLat, iLat);   B_lat = B(iLat, [3 4]);   % inputs: aileron (deg), rudder (deg)
A_lon5 = A([iLon 3], [iLon 3]);  B_lon5 = B([iLon 3], [1 2]);  % with altitude h, for altitude hold

fprintf('\n===== LONGITUDINAL MODEL  x = [V (ft/s); alpha (rad); theta (rad); q (rad/s)] =====\n');
disp('A_lon ='); disp(array2table(A_lon, 'RowNames', strcat(lonNames,'_dot'), 'VariableNames', lonNames));
disp('B_lon ='); disp(array2table(B_lon, 'RowNames', strcat(lonNames,'_dot'), 'VariableNames', {'thrust_lb','elevator_deg'}));
fprintf('\n===== LATERAL MODEL  x = [beta (rad); phi (rad); p (rad/s); r (rad/s)]  (Pooria) =====\n');
disp('A_lat ='); disp(array2table(A_lat, 'RowNames', strcat(latNames,'_dot'), 'VariableNames', latNames));
disp('B_lat ='); disp(array2table(B_lat, 'RowNames', strcat(latNames,'_dot'), 'VariableNames', {'aileron_deg','rudder_deg'}));

% Sign-convention check (Lecture 8 rule: positive deflection -> negative moment)
fprintf('\nSign check: dqdot/d(elevator) = %.4f per deg -> %s\n', B_lon(4,2), ...
        passFail(B_lon(4,2) < 0, '+elevator gives nose DOWN'));

%% 3. Open-loop modes
lon = modesOf(A_lon, 'lon');
lat = modesOf(A_lat, 'lat');
fprintf('\n===== OPEN-LOOP MODES =====\n');
fprintf('%-13s %-24s %9s %8s %10s %10s\n', 'Mode','Pole (1/s)','wn rad/s','zeta','Period s','T1/2 s');
printMode('Short period', lon.sp);
printMode('Phugoid',      lon.ph);
printMode('Dutch roll',   lat.dr);
printMode('Roll',         lat.roll);
printMode('Spiral',       lat.spiral);

%% 4. Flying qualities, MIL-F-8785C, Class IV (highly manoeuvrable), Level 1
% CAP (Control Anticipation Parameter) = wn_sp^2 / (n/alpha)
% n/alpha = change of load factor nz (in g) per radian of alpha, from nlplant output 15
n_alpha = centralDiff(xu, 8, 1e-6, 15);
CAP     = lon.sp.wn^2 / n_alpha;
fprintf('\nn/alpha = %.3f g/rad,  CAP = %.4f\n', n_alpha, CAP);

fprintf('\n===== FLYING QUALITIES (Level 1, Class IV) =====\n');
fprintf('%-38s %-10s %-12s %-12s\n', 'Criterion', 'Value', 'Cat. A', 'Cat. B');
fq('Short-period damping zeta_sp', lon.sp.zeta, lon.sp.zeta>=0.35 && lon.sp.zeta<=1.30, lon.sp.zeta>=0.30 && lon.sp.zeta<=2.00);
fq('CAP (1/s^2 per g)',            CAP,        CAP>=0.28 && CAP<=3.6,  CAP>=0.085 && CAP<=3.6);
fq('Phugoid damping zeta_ph',      lon.ph.zeta, lon.ph.zeta>0.04, lon.ph.zeta>0.04);
fq('Dutch roll damping zeta_dr',   lat.dr.zeta, lat.dr.zeta>=0.19, lat.dr.zeta>=0.08);
fq('Dutch roll zeta*wn (rad/s)',   lat.dr.zeta*lat.dr.wn, lat.dr.zeta*lat.dr.wn>=0.35, lat.dr.zeta*lat.dr.wn>=0.15);
fq('Dutch roll wn (rad/s)',        lat.dr.wn,  lat.dr.wn>=1.0, lat.dr.wn>=0.4);
fq('Roll time constant (s)',       lat.roll.tau, lat.roll.tau<=1.0, lat.roll.tau<=1.4);
spiralOK = real(lat.spiral.pole) < 0 || log(2)/real(lat.spiral.pole) >= 20;
fq('Spiral (stable, or T2 >= 20 s)', real(lat.spiral.pole), spiralOK, spiralOK);

%% 5. Figures
% 5a. Pole map
f1 = figure('Name','Open-loop poles');
plot(real(eig(A_lon)), imag(eig(A_lon)), 'bx', 'MarkerSize', 10, 'LineWidth', 1.5); hold on;
plot(real(eig(A_lat)), imag(eig(A_lat)), 'ro', 'MarkerSize', 8,  'LineWidth', 1.5);
xline(0, 'k:'); yline(0, 'k:'); grid on;
xlabel('Real part (1/s)'); ylabel('Imaginary part (rad/s)');
legend('Longitudinal', 'Lateral', 'Location', 'best');
title(sprintf('F-16 open-loop poles, %s, %.0f ft, %.0f ft/s', modelName, alt_ft, vel_fps));

% 5b. Response of the linear longitudinal model to a 1 deg elevator step
sysLon = ss(A_lon, B_lon(:,2), eye(4), zeros(4,1));
for Tend = [10 300]                            % 10 s shows the short period, 300 s the phugoid
    [y, t] = step(sysLon, Tend);
    f = figure('Name', sprintf('Elevator step %d s', Tend));
    subplot(2,2,1); plot(t, y(:,1));        grid on; ylabel('\DeltaV (ft/s)');
    subplot(2,2,2); plot(t, y(:,2)*180/pi); grid on; ylabel('\Delta\alpha (deg)');
    subplot(2,2,3); plot(t, y(:,3)*180/pi); grid on; ylabel('\Delta\theta (deg)'); xlabel('Time (s)');
    subplot(2,2,4); plot(t, y(:,4)*180/pi); grid on; ylabel('\Deltaq (deg/s)');   xlabel('Time (s)');
    sgtitle(sprintf('Linear longitudinal response to a +1 deg elevator step (%d s)', Tend));
end

% 5c. Save every figure (PNG for the report + editable .fig)
figs = findall(groot, 'Type', 'figure');
for k = 1:numel(figs)
    base = sprintf('step2d_%s', strrep(figs(k).Name, ' ', '_'));
    exportgraphics(figs(k), fullfile(outDir, [base '.png']), 'Resolution', 300);
    savefig(figs(k), fullfile(outDir, [base '.fig']));
end

%% 6. Save the numbers for Steps 3, 3e and 3f
save(fullfile(outDir, 'step2d_results.mat'), 'xu', 'cost', 'A', 'B', ...
     'A_lon', 'B_lon', 'A_lon5', 'B_lon5', 'A_lat', 'B_lat', 'lon', 'lat', ...
     'n_alpha', 'CAP', 'alt_ft', 'vel_fps', 'fidelity');
fprintf('\nSaved figures and step2d_results.mat to %s\n', outDir);

%% ===== Local functions =====
function d = centralDiff(xu, idx, h, rows)
% Central difference: (f(x+h) - f(x-h)) / 2h for the chosen outputs of nlplant
    xp = xu;  xm = xu;
    xp(idx) = xp(idx) + h;
    xm(idx) = xm(idx) - h;
    fp = nlplant(xp);  fm = nlplant(xm);
    d = (fp(rows) - fm(rows)) / (2*h);
end

function m = modeInfo(lam)
% Natural frequency, damping, period, time to half (or double) amplitude
    m.pole = lam;
    m.wn   = abs(lam);
    m.zeta = -real(lam)/abs(lam);
    if imag(lam) > 0, m.period = 2*pi/imag(lam); else, m.period = NaN; end
    m.Thalf = log(2)/(-real(lam));           % negative value would mean "time to double"
    m.tau   = -1/real(lam);                  % time constant (used for the roll mode)
end

function s = modesOf(Amat, kind)
% Name each mode from the eigenvalues of A
    ev  = eig(Amat);
    cpx = ev(imag(ev) > 1e-9);               % one of each complex pair
    rl  = ev(abs(imag(ev)) <= 1e-9);         % real poles
    if strcmp(kind, 'lon')
        [~, i] = sort(abs(cpx), 'descend');
        s.sp = modeInfo(cpx(i(1)));          % faster pair = short period
        s.ph = modeInfo(cpx(i(2)));          % slower pair = phugoid
    else
        s.dr = modeInfo(cpx(1));             % complex pair = Dutch roll
        [~, i] = sort(abs(rl), 'descend');
        s.roll   = modeInfo(rl(i(1)));       % fast real pole = roll
        s.spiral = modeInfo(rl(i(2)));       % slow real pole = spiral
    end
end

function printMode(name, m)
    if imag(m.pole) ~= 0
        poleStr = sprintf('%.5f +/- j%.5f', real(m.pole), imag(m.pole));
    else
        poleStr = sprintf('%.5f', real(m.pole));
    end
    fprintf('%-13s %-24s %9.4f %8.4f %10.3f %10.3f\n', name, poleStr, m.wn, m.zeta, m.period, m.Thalf);
end

function fq(name, val, okA, okB)
    fprintf('%-38s %-10.4f %-12s %-12s\n', name, val, passFail(okA,''), passFail(okB,''));
end

function s = passFail(ok, msg)
    if ok, s = 'PASS'; else, s = 'FAIL'; end
    if ~isempty(msg), s = [s ': ' msg]; end
end
