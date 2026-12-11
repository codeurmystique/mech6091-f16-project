function [mach, qbar, ps, rho] = F16_atmos(alt, vt)
%F16_ATMOS  Standard atmosphere used by the course model (nlplant.c, atmos).
% MECH 6091 F-16 project, outline item 2c. Put together with Claude, Nov 29, 2026.
% alt in ft, vt (airspeed) in ft/s.
% Returns Mach number, dynamic pressure qbar = 0.5*rho*V^2 (lb/ft^2),
% static pressure ps (lb/ft^2) and air density rho (slug/ft^3).
rho0 = 2.377e-3;                 % sea-level density, slug/ft^3
tfac = 1 - 0.703e-5*alt;         % temperature ratio (troposphere)
temp = 519.0*tfac;               % temperature, deg Rankine
if alt >= 35000.0, temp = 390; end   % constant above 35,000 ft
rho  = rho0*tfac^4.14;
mach = vt/sqrt(1.4*1716.3*temp); % speed of sound = sqrt(gamma*R*T)
qbar = 0.5*rho*vt^2;
ps   = 1715.0*rho*temp;
if ps == 0, ps = 1715; end
end
