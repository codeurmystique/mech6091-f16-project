function lef = F16_lef_schedule(alpha_deg, qbar, ps)
%F16_LEF_SCHEDULE  Leading-edge flap deflection (deg), steady-state schedule.
% MECH 6091 F-16 project, outline item 2c. Put together with Claude, Nov 29, 2026.
% Same schedule as the course trim (trimfun.m) and F16Block.mdl:
%   lef = 1.38*alpha - 9.05*qbar/ps + 1.45, limited to 0..25 deg.
% (F16Block adds a lead-lag filter and an actuator in front of the flap;
% in steady flight they give the same value.)
lef = 1.38*alpha_deg - 9.05*qbar/ps + 1.45;
lef = min(max(lef, 0), 25);
end
