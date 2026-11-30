function y = F16_blk_lef(u)
%F16_BLK_LEF  Simulink block "Leading-edge flap" (outline 2c).
% Input u = [12 states; Mach; qbar; ps]. Output y = flap deflection (deg).
y = F16_lef_schedule(u(8)*180/pi, u(14), u(15));
end
