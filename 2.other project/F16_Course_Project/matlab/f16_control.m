function [cmd,zdot]=f16_control(x,a,z,ref,d,c)
% Same fixed inner-loop LQI gains for linear/nonlinear/trajectory experiments.
dl=x(d.lon)-d.x0(d.lon);dt=x(d.lat)-d.x0(d.lat);
v1=[dl;a(1:2)-d.u0(1:2)];v2=[dt;a(3:4)-d.u0(3:4)];
raw=d.u0+[-d.Kxlon*v1-d.Kilon*z(1:2);-d.Kxlat*v2-d.Kilat*z(3)];
cmd=min(c.upper,max(c.lower,raw));
zdot=[ref(1)-x(3);ref(2)-x(7);ref(3)-x(4)];
% Back calculation: -Ki*zdot adds positive rate toward available command.
Ki=blkdiag(d.Kilon,d.Kilat);
zdot=zdot-.5*pinv(Ki)*(cmd-raw);
end
