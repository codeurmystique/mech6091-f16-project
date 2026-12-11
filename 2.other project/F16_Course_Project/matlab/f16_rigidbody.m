function dx=f16_rigidbody(x,F,M,c)
% Newton-Euler equations independently expressed with the inertia matrix.
V=x(7); al=x(8); be=x(9); phi=x(4); th=x(5); psi=x(6);
assert(V>100 && abs(cos(th))>.1,'F16:Envelope','Speed or Euler-angle envelope exceeded');
v=V*[cos(al)*cos(be);sin(be);sin(al)*cos(be)]; w=x(10:12);
R=[cos(th)*cos(psi), sin(phi)*sin(th)*cos(psi)-cos(phi)*sin(psi), cos(phi)*sin(th)*cos(psi)+sin(phi)*sin(psi);...
   cos(th)*sin(psi), sin(phi)*sin(th)*sin(psi)+cos(phi)*cos(psi), cos(phi)*sin(th)*sin(psi)-sin(phi)*cos(psi);...
   -sin(th),sin(phi)*cos(th),cos(phi)*cos(th)];
nav=R*v; nav(3)=-nav(3);
vd=F/(c.mass*c.massScale)-cross(w,v);
Vd=dot(v,vd)/V;
ald=(v(1)*vd(3)-v(3)*vd(1))/(v(1)^2+v(3)^2);
bed=(vd(2)*V-v(2)*Vd)/(V^2*cos(be));
ed=[1 sin(phi)*tan(th) cos(phi)*tan(th);0 cos(phi) -sin(phi);0 sin(phi)/cos(th) cos(phi)/cos(th)]*w;
wd=c.J\(M-cross(w,c.J*w));
dx=[nav;ed;Vd;ald;bed;wd];
end
