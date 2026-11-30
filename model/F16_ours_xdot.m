function [xdot, info] = F16_ours_xdot(xu, dataDir)
%F16_OURS_XDOT  Our own F-16 model: 2c forces/moments + 1b equations of motion.
% MECH 6091 F-16 project, outline items 1b and 2c. Put together with Claude, Nov 29, 2026.
% Same input as the course model nlplant: xu = [12 states; thrust (lb);
% elevator; aileron; rudder; leading-edge flap (deg)] (18th entry ignored).
% Returns the 12 state derivatives, to compare with nlplant(xu)(1:12).
x = xu(1:12); T = xu(13); el = xu(14); ail = xu(15); rud = xu(16); lef = xu(17);
Tab = F16_aero_tables(dataDir);
r2d = 180/pi;
V = max(x(7), 0.01);
[mach, qbar, ps] = F16_atmos(x(3), V);                                     % atmosphere
C = F16_aero_coeffs(Tab, x(8)*r2d, x(9)*r2d, el, ail, rud, lef, x(10), x(11), x(12), V);
[F, M] = F16_forces_moments(C, qbar, T, x(5), x(4));                       % forces and moments
xdot = F16_eom(x, F.total, M.total);                                       % equations of motion
info = struct('mach', mach, 'qbar', qbar, 'ps', ps, 'C', C, 'F', F, 'M', M);
end
