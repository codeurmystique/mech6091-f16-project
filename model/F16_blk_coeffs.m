function y = F16_blk_coeffs(u)
%F16_BLK_COEFFS  Simulink block "Aerodynamic coefficients" (outline 2c).
% Input u = [12 states; thrust; elevator; aileron; rudder (deg); flap (deg)].
% Output y = [Cx; Cy; Cz; Cl; Cm; Cn] (totals).
T = F16_aero_tables(getappdata(0, 'F16_dataDir'));
r2d = 180/pi; V = max(u(7), 0.01);
C = F16_aero_coeffs(T, u(8)*r2d, u(9)*r2d, u(14), u(15), u(16), u(17), u(10), u(11), u(12), V);
y = [C.Cx; C.Cy; C.Cz; C.Cl; C.Cm; C.Cn];
end
