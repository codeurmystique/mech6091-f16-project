%% FindF16Dynamics.m
% MECH 6091 - F-16 longitudinal and lateral linearization
% Adapted from the original script by Richard S. Russell.
%
% Save this as a SCRIPT in the course_model folder alongside trim_F16.m
% and LIN_F16Block. Run the entire file from the MATLAB Editor.
%
% For the flight condition used in Steps 3e and 3f, enter:
%   Altitude = 10000 ft
%   Velocity =   600 ft/s

clearvars;
clc;

global fi_flag_Simulink

% The course nonlinear plant reads aerodynamic tables from its folder.
scriptFolder = fileparts(mfilename('fullpath'));
cd(scriptFolder);

% Set false to produce the pole-zero maps and skip the interactive
% sequence of 10 longitudinal and 18 lateral Bode comparisons.
showBodePlots = true;

%% 1. Enter the flight condition and initial trim guesses

altitude = input('Enter the altitude for the simulation (ft): ');
velocity = input('Enter the velocity for the simulation (ft/s): ');

validateattributes(altitude, {'numeric'}, {'real','finite','scalar'});
validateattributes(velocity, {'numeric'}, {'real','finite','scalar','positive'});

thrust   = 5000;    % lbf
elevator = -0.09;   % deg
alpha    = 8.49;    % deg
rudder   = -0.01;   % deg
aileron  = 0.01;    % deg

%% 2. Trim and linearize the high-fidelity aircraft

fprintf('\nTrimming high-fidelity model...\n');
fi_flag_Simulink = 1;

[trim_state_hi, trim_thrust_hi, trim_control_hi, dLEF_hi, xu_hi] = ...
    trim_F16(thrust, elevator, alpha, aileron, rudder, velocity, altitude);

% Keep these variable names available to the course Simulink model.
trim_state_lin   = trim_state_hi(:);
trim_thrust_lin  = trim_thrust_hi;
trim_control_lin = trim_control_hi(:);
dLEF             = dLEF_hi;

% Preserve the operating-point order used by the original course script.
x0_hi = [trim_state_lin;
         trim_thrust_lin;
         trim_control_lin(1:3);
         dLEF;
         -trim_state_lin(8)*180/pi];

u0_hi = [trim_thrust_lin; trim_control_lin(1:3)];

[A_hi, B_hi, C_hi, D_hi] = linmod('LIN_F16Block', x0_hi, u0_hi);
SS_hi = ss(A_hi, B_hi, C_hi, D_hi);

%% 3. Trim and linearize the low-fidelity aircraft

fprintf('\nTrimming low-fidelity model...\n');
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

u0_lo = [trim_thrust_lin; trim_control_lin(1:3)];

[A_lo, B_lo, C_lo, D_lo] = linmod('LIN_F16Block', x0_lo, u0_lo);
SS_lo = ss(A_lo, B_lo, C_lo, D_lo);

%% 4. Define the subsystem indices
%
% The original script indexed a combined matrix:
%
%                    [ A  B ]
%                    [ C  D ]
%
% With 18 states, combined columns 19:22 are input columns 1:4
% in B and D. Likewise, combined row 21 is output row 3 in C and D.
% The indices below refer directly to A, B, C and D.

assert(isequal(size(A_hi),[18 18]) && isequal(size(A_lo),[18 18]), ...
    'The course indexing in this script expects an 18-state linearization.');

longStates  = [3 5 7 8 11 13 14];
longInputs  = [1 2];
longOutputs = [3 5 7 8 11];

latStates   = [4 6 7 9 10 12 13 15 16];
latInputs   = [1 3 4];
latOutputs  = [4 6 7 9 10 12];

%% 5. Extract the longitudinal matrices
% Seven states, two command inputs, five measured outputs.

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

%% 6. Extract the lateral-directional matrices
% Nine states, three command inputs, six measured outputs.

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

%% 7. Calculate poles and display results

long_poles_hi = pole(SS_long_hi);
long_poles_lo = pole(SS_long_lo);
lat_poles_hi  = pole(SS_lat_hi);
lat_poles_lo  = pole(SS_lat_lo);

fprintf('\nAltitude = %.3f ft\n', altitude);
fprintf('Velocity = %.3f ft/s\n', velocity);

printSubsystem('HIFI longitudinal', SS_long_hi, long_poles_hi);
printSubsystem('HIFI lateral-directional', SS_lat_hi, lat_poles_hi);
printSubsystem('LOFI longitudinal', SS_long_lo, long_poles_lo);
printSubsystem('LOFI lateral-directional', SS_lat_lo, lat_poles_lo);

%% 8. Plot the pole-zero maps

condition = sprintf('h = %.0f ft, V = %.0f ft/s', altitude, velocity);

figure('Name','Full aircraft pole-zero map','Color','w');
pzmap(SS_hi,'r',SS_lo,'b');
sgrid;
title(sprintf('Full aircraft pole-zero map: %s (red HIFI, blue LOFI)', ...
              condition));

figure('Name','Longitudinal pole-zero map','Color','w');
pzmap(SS_long_hi,'r',SS_long_lo,'b');
sgrid;
title(sprintf('Longitudinal pole-zero map: %s (red HIFI, blue LOFI)', ...
              condition));

figure('Name','Lateral-directional pole-zero map','Color','w');
pzmap(SS_lat_hi,'r',SS_lat_lo,'b');
sgrid;
title(sprintf('Lateral-directional pole-zero map: %s (red HIFI, blue LOFI)', ...
              condition));

%% 9. Compare the HIFI and LOFI Bode responses
% Each comparison uses the same input and output for both models.
% Press a key in the Command Window to advance to the next channel.

if showBodePlots
    omega = logspace(-2,2,100);   % rad/s

    longOutputNames = {'Altitude','Pitch angle','Airspeed', ...
                       'Angle of attack','Pitch rate'};
    longInputNames  = {'Thrust command','Elevator command'};

    latOutputNames = {'Bank angle','Heading','Airspeed', ...
                      'Sideslip','Roll rate','Yaw rate'};
    latInputNames  = {'Thrust command','Aileron command','Rudder command'};

    bodeFig = figure('Name','HIFI and LOFI Bode comparisons','Color','w');

    plotChannels(bodeFig, SS_long_hi, SS_long_lo, omega, ...
                 longOutputNames, longInputNames, 'Longitudinal', 0);

    plotChannels(bodeFig, SS_lat_hi, SS_lat_lo, omega, ...
                 latOutputNames, latInputNames, 'Lateral-directional', 10);
end

fprintf('\nFindF16Dynamics completed.\n');

%% Local functions - keep these at the end of the script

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

    % For a continuous-time pole lambda:
    %   natural frequency = abs(lambda)
    %   damping ratio     = -real(lambda)/abs(lambda)
    % An exact zero pole has an undefined damping ratio.
    poles = poles(:);
    wn = abs(poles);
    zeta = NaN(size(wn));
    nonzero = wn > 0;
    zeta(nonzero) = -real(poles(nonzero))./wn(nonzero);

    poleTable = table(real(poles), imag(poles), wn, zeta, ...
        'VariableNames', {'RealPart','ImagPart','Wn_rad_s','DampingRatio'});

    disp(poleTable);
end

function plotChannels(fig, sysHi, sysLo, omega, ...
                      outputNames, inputNames, direction, count)
    for iy = 1:numel(outputNames)
        for iu = 1:numel(inputNames)
            count = count + 1;

            figure(fig);
            clf(fig);

            bode(sysHi(iy,iu),'r',sysLo(iy,iu),'b--',omega);
            grid on;
            legend('HIFI','LOFI','Location','best');

            label = sprintf('Bode %d/28 - %s: %s to %s', ...
                            count, direction, inputNames{iu}, outputNames{iy});
            title(label);
            drawnow;

            fprintf('%s\n', label);
            if count < 28
                fprintf('Press a key in the Command Window to continue.\n');
                pause;
            end
        end
    end
end