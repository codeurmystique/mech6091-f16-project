%% FindF16Dynamics.m
% MECH 6091 - Linearize the HIFI and LOFI F-16 course models.
%
% Save this script in course_model, alongside trim_F16.m and LIN_F16Block.
% For the project flight condition, enter 10000 ft and 600 ft/s.
%
% Outputs in the MATLAB workspace:
%   A_hi, B_hi, C_hi, D_hi       Full HIFI linearization
%   A_lo, B_lo, C_lo, D_lo       Full LOFI linearization
%   SS_long_hi, SS_long_lo       Longitudinal subsystems
%   SS_lat_hi, SS_lat_lo         Lateral-directional subsystems
%   long_poles_hi, long_poles_lo Longitudinal poles
%   lat_poles_hi, lat_poles_lo   Lateral-directional poles

clearvars;
clc;

global fi_flag_Simulink

% The nonlinear plant reads aerodynamic tables from the course folder.
scriptFolder = fileparts(mfilename('fullpath'));
cd(scriptFolder);

showBodePlots = true;

%% 1. Flight condition and initial trim guesses

altitude = input('Enter altitude (ft): ');
velocity = input('Enter velocity (ft/s): ');

validateattributes(altitude, {'numeric'}, {'real','finite','scalar'});
validateattributes(velocity, {'numeric'}, {'real','finite','scalar','positive'});

thrust   = 5000;     % lbf
elevator = -0.09;    % deg
alpha    = 8.49;     % deg
aileron  = 0.01;     % deg
rudder   = -0.01;    % deg

%% 2. Trim and linearize the high-fidelity model

fprintf('\nTrimming the high-fidelity model...\n');
fi_flag_Simulink = 1;

[trim_state_hi, trim_thrust_hi, trim_control_hi, dLEF_hi, xu_hi] = ...
    trim_F16(thrust, elevator, alpha, aileron, rudder, velocity, altitude);

% These names are also available to the course Simulink model.
trim_state_lin   = trim_state_hi(:);
trim_thrust_lin  = trim_thrust_hi;
trim_control_lin = trim_control_hi(:);
dLEF             = dLEF_hi;

x0_hi = [trim_state_lin;
         trim_thrust_lin;
         trim_control_lin(1:3);
         dLEF;
         -trim_state_lin(8)*180/pi];

u0_hi = [trim_thrust_lin;
         trim_control_lin(1:3)];

[A_hi, B_hi, C_hi, D_hi] = linmod('LIN_F16Block', x0_hi, u0_hi);
SS_hi = ss(A_hi, B_hi, C_hi, D_hi);

%% 3. Trim and linearize the low-fidelity model

fprintf('\nTrimming the low-fidelity model...\n');
fi_flag_Simulink = 0;

[trim_state_lo, trim_thrust_lo, trim_control_lo, dLEF_lo, xu_lo] = ...
    trim_F16(thrust, elevator, alpha, aileron, rudder, velocity, altitude);

trim_state_lin   = trim_state_lo(:);
trim_thrust_lin  = trim_thrust_lo;
trim_control_lin = trim_control_lo(:);
dLEF             = dLEF_lo;

x0_lo = [trim_state_lin;
         trim_thrust_lin;
         trim_control_lin(1:3);
         dLEF;
         -trim_state_lin(8)*180/pi];

u0_lo = [trim_thrust_lin;
         trim_control_lin(1:3)];

[A_lo, B_lo, C_lo, D_lo] = linmod('LIN_F16Block', x0_lo, u0_lo);
SS_lo = ss(A_lo, B_lo, C_lo, D_lo);

%% 4. Extract the longitudinal subsystems

assert(isequal(size(A_hi), [18 18]) && isequal(size(A_lo), [18 18]), ...
    'The state indices in this course script expect 18-state models.');

% Indices refer directly to A, B, C, D.
longStates  = [3 5 7 8 11 13 14];
longInputs  = [1 2];
longOutputs = [3 5 7 8 11];

A_longitude_hi = A_hi(longStates, longStates);
B_longitude_hi = B_hi(longStates, longInputs);
C_longitude_hi = C_hi(longOutputs, longStates);
D_longitude_hi = D_hi(longOutputs, longInputs);

A_longitude_lo = A_lo(longStates, longStates);
B_longitude_lo = B_lo(longStates, longInputs);
C_longitude_lo = C_lo(longOutputs, longStates);
D_longitude_lo = D_lo(longOutputs, longInputs);

SS_long_hi = ss(A_longitude_hi, B_longitude_hi, ...
                C_longitude_hi, D_longitude_hi);

SS_long_lo = ss(A_longitude_lo, B_longitude_lo, ...
                C_longitude_lo, D_longitude_lo);

%% 5. Extract the lateral-directional subsystems

latStates  = [4 6 7 9 10 12 13 15 16];
latInputs  = [1 3 4];
latOutputs = [4 6 7 9 10 12];

A_lateral_hi = A_hi(latStates, latStates);
B_lateral_hi = B_hi(latStates, latInputs);
C_lateral_hi = C_hi(latOutputs, latStates);
D_lateral_hi = D_hi(latOutputs, latInputs);

A_lateral_lo = A_lo(latStates, latStates);
B_lateral_lo = B_lo(latStates, latInputs);
C_lateral_lo = C_lo(latOutputs, latStates);
D_lateral_lo = D_lo(latOutputs, latInputs);

SS_lat_hi = ss(A_lateral_hi, B_lateral_hi, ...
               C_lateral_hi, D_lateral_hi);

SS_lat_lo = ss(A_lateral_lo, B_lateral_lo, ...
               C_lateral_lo, D_lateral_lo);

%% 6. Display matrices and poles

long_poles_hi = pole(SS_long_hi);
long_poles_lo = pole(SS_long_lo);
lat_poles_hi  = pole(SS_lat_hi);
lat_poles_lo  = pole(SS_lat_lo);

fprintf('\nFlight condition: %.0f ft and %.0f ft/s\n', altitude, velocity);

printSubsystem('HIFI longitudinal', SS_long_hi, long_poles_hi);
printSubsystem('HIFI lateral-directional', SS_lat_hi, lat_poles_hi);
printSubsystem('LOFI longitudinal', SS_long_lo, long_poles_lo);
printSubsystem('LOFI lateral-directional', SS_lat_lo, lat_poles_lo);

%% 7. Pole-zero maps

condition = sprintf('h = %.0f ft, V = %.0f ft/s', altitude, velocity);

figure('Name', 'Full aircraft pole-zero map', 'Color', 'w');
pzmap(SS_hi, 'r', SS_lo, 'b');
sgrid;
title(sprintf('Full aircraft: %s (red HIFI, blue LOFI)', condition));

figure('Name', 'Longitudinal pole-zero map', 'Color', 'w');
pzmap(SS_long_hi, 'r', SS_long_lo, 'b');
sgrid;
title(sprintf('Longitudinal: %s (red HIFI, blue LOFI)', condition));

figure('Name', 'Lateral-directional pole-zero map', 'Color', 'w');
pzmap(SS_lat_hi, 'r', SS_lat_lo, 'b');
sgrid;
title(sprintf('Lateral-directional: %s (red HIFI, blue LOFI)', condition));

%% 8. Interactive Bode comparisons

if showBodePlots
    omega = logspace(-2, 2, 100);   % rad/s

    longOutputNames = {'Altitude', 'Pitch angle', 'Airspeed', ...
                       'Angle of attack', 'Pitch rate'};
    longInputNames = {'Thrust command', 'Elevator command'};

    latOutputNames = {'Bank angle', 'Heading', 'Airspeed', ...
                      'Sideslip', 'Roll rate', 'Yaw rate'};
    latInputNames = {'Thrust command', 'Aileron command', 'Rudder command'};

    nLong = numel(longOutputNames) * numel(longInputNames);
    nLat  = numel(latOutputNames) * numel(latInputNames);
    total = nLong + nLat;

    % Use an initially empty graphics handle. plotChannels creates the
    % window and returns its current handle for the next group of plots.
    bodeFig = gobjects(1);

    bodeFig = plotChannels(bodeFig, SS_long_hi, SS_long_lo, omega, ...
        longOutputNames, longInputNames, 'Longitudinal', 0, total);

    bodeFig = plotChannels(bodeFig, SS_lat_hi, SS_lat_lo, omega, ...
        latOutputNames, latInputNames, 'Lateral-directional', nLong, total);
end

fprintf('\nFindF16Dynamics completed.\n');

%% Local functions

function printSubsystem(label, sys, poles)
    fprintf('\n===== %s =====\n', label);

    fprintf('A (%d x %d)\n', size(sys.A,1), size(sys.A,2));
    disp(sys.A);

    fprintf('B (%d x %d)\n', size(sys.B,1), size(sys.B,2));
    disp(sys.B);

    fprintf('C (%d x %d)\n', size(sys.C,1), size(sys.C,2));
    disp(sys.C);

    fprintf('D (%d x %d)\n', size(sys.D,1), size(sys.D,2));
    disp(sys.D);

    poles = poles(:);
    wn = abs(poles);

    % Damping ratio is undefined for an exact pole at the origin.
    zeta = NaN(size(wn));
    nonzero = wn > 0;
    zeta(nonzero) = -real(poles(nonzero)) ./ wn(nonzero);

    poleTable = table(real(poles), imag(poles), wn, zeta, ...
        'VariableNames', {'RealPart', 'ImagPart', ...
                          'Wn_rad_s', 'DampingRatio'});
    disp(poleTable);
end

function fig = plotChannels(fig, sysHi, sysLo, omega, ...
        outputNames, inputNames, direction, count, total)

    for iy = 1:numel(outputNames)
        for iu = 1:numel(inputNames)
            count = count + 1;

            % Calculate magnitude and phase for this input-output pair.
            [magHi, phaseHi] = bode(sysHi(iy,iu), omega);
            [magLo, phaseLo] = bode(sysLo(iy,iu), omega);

            % bode returns magnitude as an absolute amplitude ratio.
            magHiDb = 20*log10(magHi(:));
            magLoDb = 20*log10(magLo(:));

            % The user may have closed the window during the previous pause.
            if ~isgraphics(fig, 'figure')
                fig = figure('Name', 'HIFI and LOFI Bode comparisons', ...
                             'NumberTitle', 'off', 'Color', 'w');
            else
                clf(fig);
            end

            layout = tiledlayout(fig, 2, 1, ...
                'TileSpacing', 'compact', 'Padding', 'compact');

            axMag = nexttile(layout);
            semilogx(axMag, omega(:), magHiDb, 'r-', ...
                            omega(:), magLoDb, 'b--', 'LineWidth', 1.3);
            grid(axMag, 'on');
            ylabel(axMag, 'Magnitude (dB)');
            legend(axMag, 'HIFI', 'LOFI', 'Location', 'best');

            axPhase = nexttile(layout);
            semilogx(axPhase, omega(:), phaseHi(:), 'r-', ...
                              omega(:), phaseLo(:), 'b--', 'LineWidth', 1.3);
            grid(axPhase, 'on');
            ylabel(axPhase, 'Phase (deg)');
            xlabel(axPhase, 'Angular frequency (rad/s)');

            label = sprintf('Bode %d/%d - %s: %s to %s', ...
                count, total, direction, inputNames{iu}, outputNames{iy});
            title(layout, label);
            drawnow;

            fprintf('%s\n', label);
            if count < total
                fprintf('Press a key in the Command Window for the next channel.\n');
                pause;
            end
        end
    end
end