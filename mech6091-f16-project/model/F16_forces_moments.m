function [F, M] = F16_forces_moments(C, qbar, T, theta, phi)
%F16_FORCES_MOMENTS  All forces and moments on the F-16, term by term (body axes).
% MECH 6091 F-16 project, outline item 2c. Put together with Claude, Nov 29, 2026.
% C: total coefficients (F16_aero_coeffs); qbar in lb/ft^2; T thrust in lb;
% theta, phi in rad.
% F = struct of force terms (lb), M = struct of moment terms (lb*ft):
%   F.aero  = qbar*S*[Cx; Cy; Cz]          aerodynamic force
%   F.thrust = [T; 0; 0]                    along the body x-axis, through the CG
%   F.grav  = m*g*[-sin(theta); sin(phi)cos(theta); cos(phi)cos(theta)]
%   M.aero  = [qbar*S*b*Cl; qbar*S*cbar*Cm; qbar*S*b*Cn]
% Thrust and gravity act at the CG, so they give no moment.
S = 300.0; b = 30.0; cbar = 11.32; m = 636.94; g = 32.17;
F.aero   = qbar*S*[C.Cx; C.Cy; C.Cz];
F.thrust = [T; 0; 0];
F.grav   = m*g*[-sin(theta); sin(phi)*cos(theta); cos(phi)*cos(theta)];
F.total  = F.aero + F.thrust + F.grav;
M.aero   = [qbar*S*b*C.Cl; qbar*S*cbar*C.Cm; qbar*S*b*C.Cn];
M.total  = M.aero;
end
