function y = F16_blk_gravity(u)
%F16_BLK_GRAVITY  Simulink block "Gravity force" (outline 2c). Input u = 12 states.
% Output y = weight in body axes, m*g*[-sin(theta); sin(phi)cos(theta); cos(phi)cos(theta)] (lb).
m = 636.94; g = 32.17; phi = u(4); theta = u(5);
y = m*g*[-sin(theta); sin(phi)*cos(theta); cos(phi)*cos(theta)];
end
