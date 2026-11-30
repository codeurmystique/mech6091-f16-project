function C = F16_aero_coeffs(T, alpha_deg, beta_deg, el, ail, rud, lef, P, Q, R, vt)
%F16_AERO_COEFFS  Total aerodynamic coefficients of the HIFI F-16.
% MECH 6091 F-16 project, outline item 2c. Put together with Claude, Nov 29, 2026.
% Same build-up as the course model (nlplant.c, HIFI branch, after the NASA
% report TP-1538 pp. 37-40):
%   basic table value + leading-edge-flap increment + aileron/rudder
%   increments + rate (damping) terms + CG-shift term.
% Inputs: T from F16_aero_tables; alpha, beta, el, ail, rud, lef in deg;
% P, Q, R in rad/s; vt in ft/s.
% Output: struct C with Cx, Cy, Cz (forces) and Cl, Cm, Cn (moments), all totals.

B = 30.0; cbar = 11.32;          % span and mean chord, ft
xcgr = 0.35; xcg = 0.30;         % data reference CG and actual CG (fractions of cbar)
dail = ail/21.5;                 % aileron normalised by its 21.5 deg limit
drud = rud/30.0;                 % rudder normalised by its 30 deg limit
dlef = 1 - lef/25.0;             % leading-edge flap normalised (as in nlplant.c)
a = alpha_deg; b = beta_deg;

% --- table look-ups (hifi_C, hifi_damping, hifi_C_lef, ... in the C code)
Cx = T.Cx(a,b,el);  Cz = T.Cz(a,b,el);  Cm = T.Cm(a,b,el);
Cy = T.Cy(a,b);     Cn = T.Cn(a,b,el);  Cl = T.Cl(a,b,el);
Cxq = T.CXq(a); Cyr = T.CYr(a); Cyp = T.CYp(a); Czq = T.CZq(a);
Clr = T.CLr(a); Clp = T.CLp(a); Cmq = T.CMq(a); Cnr = T.CNr(a); Cnp = T.CNp(a);
d_Cx_lef = T.Cx_lef(a,b) - T.Cx(a,b,0);
d_Cz_lef = T.Cz_lef(a,b) - T.Cz(a,b,0);
d_Cm_lef = T.Cm_lef(a,b) - T.Cm(a,b,0);
d_Cy_lef = T.Cy_lef(a,b) - T.Cy(a,b);
d_Cn_lef = T.Cn_lef(a,b) - T.Cn(a,b,0);
d_Cl_lef = T.Cl_lef(a,b) - T.Cl(a,b,0);
d_Cxq_lef = T.delta_CXq_lef(a); d_Cyr_lef = T.delta_CYr_lef(a);
d_Cyp_lef = T.delta_CYp_lef(a); d_Czq_lef = T.delta_CZq_lef(a); %#ok<NASGU> (not used by the course code, see dZdQ)
d_Clr_lef = T.delta_CLr_lef(a); d_Clp_lef = T.delta_CLp_lef(a);
d_Cmq_lef = T.delta_CMq_lef(a); d_Cnr_lef = T.delta_CNr_lef(a);
d_Cnp_lef = T.delta_CNp_lef(a);
d_Cy_r30 = T.Cy_r30(a,b) - T.Cy(a,b);
d_Cn_r30 = T.Cn_r30(a,b) - T.Cn(a,b,0);
d_Cl_r30 = T.Cl_r30(a,b) - T.Cl(a,b,0);
d_Cy_a20 = T.Cy_a20(a,b) - T.Cy(a,b);
d_Cy_a20_lef = T.Cy_a20_lef(a,b) - T.Cy_lef(a,b) - d_Cy_a20;
d_Cn_a20 = T.Cn_a20(a,b) - T.Cn(a,b,0);
d_Cn_a20_lef = T.Cn_a20_lef(a,b) - T.Cn_lef(a,b) - d_Cn_a20;
d_Cl_a20 = T.Cl_a20(a,b) - T.Cl(a,b,0);
d_Cl_a20_lef = T.Cl_a20_lef(a,b) - T.Cl_lef(a,b) - d_Cl_a20;
d_Cnbeta = T.delta_CNbeta(a); d_Clbeta = T.delta_CLbeta(a);
d_Cm = T.delta_Cm(a); eta_el = T.eta_el(el); d_Cm_ds = 0;   % deep stall ignored

% --- totals (as in nlplant.c)
dXdQ = (cbar/(2*vt))*(Cxq + d_Cxq_lef*dlef);
C.Cx = Cx + d_Cx_lef*dlef + dXdQ*Q;
dZdQ = (cbar/(2*vt))*(Czq + d_Cz_lef*dlef);     % the course code uses delta_Cz_lef here
C.Cz = Cz + d_Cz_lef*dlef + dZdQ*Q;
dMdQ = (cbar/(2*vt))*(Cmq + d_Cmq_lef*dlef);
C.Cm = Cm*eta_el + C.Cz*(xcgr - xcg) + d_Cm_lef*dlef + dMdQ*Q + d_Cm + d_Cm_ds;
dYdail = d_Cy_a20 + d_Cy_a20_lef*dlef;
dYdR = (B/(2*vt))*(Cyr + d_Cyr_lef*dlef);
dYdP = (B/(2*vt))*(Cyp + d_Cyp_lef*dlef);
C.Cy = Cy + d_Cy_lef*dlef + dYdail*dail + d_Cy_r30*drud + dYdR*R + dYdP*P;
dNdail = d_Cn_a20 + d_Cn_a20_lef*dlef;
dNdR = (B/(2*vt))*(Cnr + d_Cnr_lef*dlef);
dNdP = (B/(2*vt))*(Cnp + d_Cnp_lef*dlef);
C.Cn = Cn + d_Cn_lef*dlef - C.Cy*(xcgr - xcg)*(cbar/B) + dNdail*dail ...
       + d_Cn_r30*drud + dNdR*R + dNdP*P + d_Cnbeta*b;
dLdail = d_Cl_a20 + d_Cl_a20_lef*dlef;
dLdR = (B/(2*vt))*(Clr + d_Clr_lef*dlef);
dLdP = (B/(2*vt))*(Clp + d_Clp_lef*dlef);
C.Cl = Cl + d_Cl_lef*dlef + dLdail*dail + d_Cl_r30*drud + dLdR*R + dLdP*P + d_Clbeta*b;

v = [C.Cx C.Cy C.Cz C.Cl C.Cm C.Cn];
if any(isnan(v))
    error('F16_aero_coeffs: alpha = %.2f or beta = %.2f deg is outside the wind-tunnel tables.', a, b);
end
end
