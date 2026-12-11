function xdot = F16_eom(x, Ftot, Mtot)
%F16_EOM  The 12 rigid-body equations of motion derived in Step 1a.
% MECH 6091 F-16 project, outline item 1b. Put together with Claude, Nov 29, 2026.
% x    = [npos epos alt phi theta psi V alpha beta p q r] (ft, rad, ft/s, rad/s)
% Ftot = total body-axis force [X; Y; Z] in lb (aero + thrust + gravity)
% Mtot = total moment about the CG [L; M; N] in lb*ft
% xdot = time derivatives of the 12 states (report Section 3).
m = 636.94; Ix = 9496.0; Iy = 55814.0; Iz = 63100.0; Ixz = 982.0; heng = 0;
phi = x(4); theta = x(5); psi = x(6);
V = max(x(7), 0.01); alpha = x(8); beta = x(9); p = x(10); q = x(11); r = x(12);

% body velocities from V, alpha, beta (report Section 3.7)
u = V*cos(alpha)*cos(beta);  v = V*sin(beta);  w = V*sin(alpha)*cos(beta);

% force equations (Section 3.2): udot = rv - qw + X/m, ... (gravity is inside Ftot)
udot = r*v - q*w + Ftot(1)/m;
vdot = p*w - r*u + Ftot(2)/m;
wdot = q*u - p*v + Ftot(3)/m;

% V, alpha, beta rates (Section 3.7)
Vdot     = (u*udot + v*vdot + w*wdot)/V;
alphadot = (u*wdot - w*udot)/(u^2 + w^2);
betadot  = (V*vdot - v*Vdot)/(V^2*cos(beta));

% moment equations (Section 3.3), roll and yaw solved together with Gamma
Gam = Ix*Iz - Ixz^2;
Lp  = Mtot(1) - (Iz - Iy)*q*r + Ixz*p*q;
Np  = Mtot(3) - (Iy - Ix)*p*q - Ixz*q*r + q*heng;   % heng = 0 in the course model
pdot = (Iz*Lp + Ixz*Np)/Gam;
qdot = (Mtot(2) - (Ix - Iz)*p*r - Ixz*(p^2 - r^2) - r*heng)/Iy;
rdot = (Ixz*Lp + Ix*Np)/Gam;

% kinematic equations (Section 3.4)
phidot   = p + (q*sin(phi) + r*cos(phi))*tan(theta);
thetadot = q*cos(phi) - r*sin(phi);
psidot   = (q*sin(phi) + r*cos(phi))/cos(theta);

% navigation equations (Section 3.5)
cth = cos(theta); sth = sin(theta); cph = cos(phi); sph = sin(phi);
cps = cos(psi); sps = sin(psi);
ndot = u*cth*cps + v*(sph*sth*cps - cph*sps) + w*(cph*sth*cps + sph*sps);
edot = u*cth*sps + v*(sph*sth*sps + cph*cps) + w*(cph*sth*sps - sph*cps);
hdot = u*sth - v*sph*cth - w*cph*cth;

xdot = [ndot; edot; hdot; phidot; thetadot; psidot; Vdot; alphadot; betadot; pdot; qdot; rdot];
end
