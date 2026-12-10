%% F16_demo_animation.m
% MECH 6091 F-16 project - demo video (Steps 4 and 5).
% Put together with Claude, Dec 9, 2026.
%
% GOAL (plain words): turn the numbers from Step 3f into something you can
% watch: a 3D F-16 flying the climbing turn commanded by OUR autopilot on the
% professor's NONLINEAR model, seen from a chase camera, with live plots of
% altitude, heading and bank beside it. The result is saved as an .mp4 for
% the demo and the presentation.
%
% The script does 5 things:
%   1. loads the Step 3f flight (run 1: +330 ft and +10 deg heading, constant
%      speed) from figures\step3f\step3f_results.mat
%   2. turns each moment of the flight into a position (north, east, up) and an
%      attitude (bank phi, pitch theta, heading psi)
%   3. draws a simple 3D jet (about F-16 size: 49 ft long, 31 ft span) and a
%      reference grid at the starting altitude, so the climb is visible
%   4. moves the jet and a chase camera frame by frame, with live plots of
%      altitude change, heading and bank on the right
%   5. records every frame into figures\demo\F16_climbing_turn.mp4
%
% How the attitude is drawn: the jet's shape is defined in BODY axes
% (x forward, y right wing, z down). The rotation body -> north-east-down is
%   R = Rz(psi) * Ry(theta) * Rx(phi)       (yaw, then pitch, then roll)
% the same Euler-angle order as our Step 1a equations. Then north-east-down is
% swapped to the plot's east-north-up.
%
% Settings you may change: playback speed (2 = the 60 s flight plays in 30 s),
% which run (1 = climbing turn, 2 = speed step), camera distance.
%
% INPUT : figures\step3f\step3f_results.mat
% OUTPUT: figures\demo\F16_climbing_turn.mp4 (or ..._speed_step.mp4)

clear; clc; close all;

%% 0. Settings
base     = 'C:\Users\ogech\MATLAB Drive\MECH6091';
inFile   = fullfile(base, 'figures', 'step3f', 'step3f_results.mat');
vidDir   = fullfile(base, 'figures', 'demo');
runIdx   = 1;          % 1 = climbing turn, 2 = speed step
speedUp  = 2;          % video plays 2x faster than real time
fps      = 30;         % video frames per second
camBack  = 260;        % chase camera distance behind the jet (ft)
camUp    = 70;         % chase camera height above the jet (ft)
camSide  = 140;        % chase camera offset to the jet's right (ft): a 3/4 view shows climb and bank
if ~exist(vidDir, 'dir'), mkdir(vidDir); end
r2d = 180/pi;

%% 1. Load the 3f flight
S = load(inFile);
R = S.res(runIdx);
t = R.t;  x = R.x;                       % course states: npos epos alt phi theta psi Vt alpha beta p q r
N = x(:,1) - x(1,1);  E = x(:,2) - x(1,2);  U = x(:,3);   % ft
phi = x(:,4);  theta = x(:,5);  psi = x(:,6);              % rad
h0  = S.trim_state(3);  V0 = S.trim_state(7);
fprintf('Run %d: %s\n', runIdx, R.name);
fprintf('Flight: %.0f s, %.0f ft north, %.0f ft east, climb %.1f ft\n', t(end), N(end), E(end), U(end)-h0);

%% 2-3. Figure, jet shape, grid
% sized as a fraction of YOUR screen (works with any resolution or display scaling)
fig = figure('Color','w', 'WindowStyle','normal', 'Units','normalized', 'OuterPosition',[0.03 0.05 0.94 0.9]);
ax  = axes('Parent',fig, 'Position',[0.02 0.06 0.62 0.88]);  hold(ax,'on');
axis(ax,'equal');  axis(ax,'off');  set(ax,'Projection','perspective');
light(ax,'Position',[1 -1 2],'Style','infinite');  lighting(ax,'gouraud');

% reference grid at the starting altitude (every 500 ft), covering the whole path
gs = 500;
xr = floor(min(E)/gs)*gs-2000 : gs : ceil(max(E)/gs)*gs+2000;
yr = floor(min(N)/gs)*gs-2000 : gs : ceil(max(N)/gs)*gs+2000;
for xv = xr, plot3(ax, [xv xv], [yr(1) yr(end)], [h0 h0], 'Color',[0.75 0.82 0.9]); end
for yv = yr, plot3(ax, [xr(1) xr(end)], [yv yv], [h0 h0], 'Color',[0.75 0.82 0.9]); end

% simple jet in body axes (ft): x forward, y right, z down
P = {};  C = {};
P{end+1} = [ 8 0 0; -10 15.5 0; -14 15.5 0; -14 -15.5 0; -10 -15.5 0];      C{end+1} = [0.55 0.6 0.65]; % wing
P{end+1} = [25 0 0; 15 2 0; -24 2 0; -24 -2 0; 15 -2 0];                     C{end+1} = [0.45 0.5 0.55]; % fuselage (top)
P{end+1} = [25 0 0; 15 0 -2.5; -24 0 -2; -24 0 1.5; 15 0 2];                 C{end+1} = [0.45 0.5 0.55]; % fuselage (side)
P{end+1} = [-17 0 0; -24 9 0; -26.5 9 0; -26.5 -9 0; -24 -9 0];              C{end+1} = [0.55 0.6 0.65]; % horizontal tail
P{end+1} = [-13 0 -2; -23.5 0 -13; -26.5 0 -13; -26 0 -2];                   C{end+1} = [0.35 0.4 0.45]; % vertical tail
P{end+1} = [18 0 -2.3; 12 0.9 -2.6; 6 0 -2.6; 12 -0.9 -2.6];                  C{end+1} = [0.2 0.35 0.6];  % canopy
hg = hgtransform('Parent', ax);
for k = 1:numel(P)
    patch('Parent',hg, 'XData',P{k}(:,1), 'YData',P{k}(:,2), 'ZData',P{k}(:,3), ...
          'FaceColor',C{k}, 'EdgeColor',[0.15 0.15 0.15], 'FaceLighting','gouraud');
end
trail = plot3(ax, NaN, NaN, NaN, 'Color',[0.85 0.33 0.1], 'LineWidth',2);
shadow = plot3(ax, NaN, NaN, NaN, ':', 'Color',[0.4 0.4 0.4], 'LineWidth',1);
txt = annotation(fig, 'textbox', [0.03 0.83 0.4 0.12], 'EdgeColor','none', ...
                 'FontName','Consolas', 'FontSize',12, 'Interpreter','none');
annotation(fig, 'textbox', [0.03 0.02 0.6 0.05], 'EdgeColor','none', 'FontSize',10, ...
           'String', 'MECH 6091 F-16 project: our autopilot flying the course nonlinear F-16 (HIFI, 10,000 ft, 600 ft/s)');

% live plots on the right
lbl = {'\Deltah altitude (ft)', '\psi heading (deg)', '\phi bank (deg)'};
dat = [U-h0, (psi - psi(1))*r2d, phi*r2d];
cmd = {330*(R.name(1)=='C'), 10*(R.name(1)=='C'), []};
axr = gobjects(3,1);  ln = gobjects(3,1);  mk = gobjects(3,1);
for k = 1:3
    axr(k) = axes('Parent',fig, 'Position',[0.70 0.70-0.30*(k-1) 0.27 0.22]); hold(axr(k),'on'); grid(axr(k),'on');
    plot(axr(k), t, dat(:,k), 'Color',[0.85 0.85 0.85]);                % whole flight, faint
    if ~isempty(cmd{k}) && cmd{k} ~= 0, plot(axr(k), [S.tStep t(end)], cmd{k}*[1 1], 'k--'); end
    ln(k)  = plot(axr(k), NaN, NaN, 'Color',[0 0.45 0.74], 'LineWidth',1.5);
    mk(k) = plot(axr(k), NaN, NaN, 'o', 'MarkerFaceColor',[0 0.45 0.74], 'MarkerEdgeColor','none');
    ylabel(axr(k), lbl{k});  xlim(axr(k), [0 t(end)]);
    yl = [min(dat(:,k)) max(dat(:,k))];  if diff(yl) < 1e-6, yl = yl + [-1 1]; end
    ylim(axr(k), yl + [-0.1 0.1]*diff(yl));
end
xlabel(axr(3), 'Time (s)');

%% 4-5. Animate and record
names = {'F16_climbing_turn.mp4', 'F16_speed_step.mp4'};
vw = VideoWriter(fullfile(vidDir, names{runIdx}), 'MPEG-4');
vw.FrameRate = fps;  vw.Quality = 95;  open(vw);
tf = 0 : speedUp/fps : t(end);                       % flight times shown in the video
T  = [0 1 0; 1 0 0; 0 0 -1];                          % north-east-down -> east-north-up
fprintf('Recording %d frames ...\n', numel(tf));
for f = 1:numel(tf)
    i = find(t <= tf(f), 1, 'last');
    Rb = Rz(psi(i)) * Ry(theta(i)) * Rx(phi(i));  % body -> NED
    M  = eye(4);  M(1:3,1:3) = T*Rb;  M(1:3,4) = [E(i); N(i); U(i)];
    set(hg, 'Matrix', M);
    j = max(i-5, 1);   % stop the trail about 30 ft behind the jet (5 samples x 0.01 s x 600 ft/s)
    set(trail,  'XData',E(1:j), 'YData',N(1:j), 'ZData',U(1:j));
    set(shadow, 'XData',E(1:i), 'YData',N(1:i), 'ZData',h0*ones(i,1));
    fwd = [sin(psi(i)); cos(psi(i)); 0];               % heading direction in east-north
    rgt = [cos(psi(i)); -sin(psi(i)); 0];              % right-wing direction in east-north
    pos = [E(i); N(i); U(i)];
    campos(ax, (pos - camBack*fwd + camSide*rgt + [0;0;camUp])');  camtarget(ax, pos');
    camup(ax, [0 0 1]);  camva(ax, 28);
    set(txt, 'String', sprintf(['t = %5.1f s\naltitude change  %7.1f ft\n' ...
             'speed change     %7.1f ft/s\nheading change   %7.2f deg\nbank             %7.2f deg'], ...
             t(i), U(i)-h0, x(i,7)-V0, (psi(i)-psi(1))*r2d, phi(i)*r2d));
    for k = 1:3
        set(ln(k), 'XData',t(1:i), 'YData',dat(1:i,k));
        set(mk(k),'XData',t(i),   'YData',dat(i,k));
    end
    drawnow;
    F = getframe(fig);  img = F.cdata;
    if f == 1, sz = 2*floor([size(img,1) size(img,2)]/2); end   % MP4 needs even sizes
    writeVideo(vw, img(1:sz(1), 1:sz(2), :));
end
close(vw);
fprintf('Video saved: %s\n', fullfile(vidDir, names{runIdx}));

%% ===== Local functions (rotation matrices, angle in rad) =====
function Rm = Rx(a), Rm = [1 0 0; 0 cos(a) -sin(a); 0 sin(a) cos(a)]; end
function Rm = Ry(a), Rm = [cos(a) 0 sin(a); 0 1 0; -sin(a) 0 cos(a)]; end
function Rm = Rz(a), Rm = [cos(a) -sin(a) 0; sin(a) cos(a) 0; 0 0 1]; end