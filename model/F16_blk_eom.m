function y = F16_blk_eom(u)
%F16_BLK_EOM  Simulink block "Equations of motion" (outline 1b).
% Input u = [12 states; total force X, Y, Z (lb); total moment L, M, N (lb*ft)].
% Output y = the 12 state derivatives (Step 1a equations, F16_eom.m).
y = F16_eom(u(1:12), u(13:15), u(16:18));
end
