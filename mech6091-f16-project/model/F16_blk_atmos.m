function y = F16_blk_atmos(u)
%F16_BLK_ATMOS  Simulink block "Atmosphere" (outline 2c). Input u = 12 states.
% Output y = [Mach; qbar (lb/ft^2); ps (lb/ft^2)].
[mach, qbar, ps] = F16_atmos(u(3), max(u(7), 0.01));
y = [mach; qbar; ps];
end
