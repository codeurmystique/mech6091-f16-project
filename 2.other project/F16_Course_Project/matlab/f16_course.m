function chi=f16_course(x)
% Ground-track azimuth, avoiding a heading/sideslip ambiguity during turns.
a=x(8);b=x(9);ph=x(4);th=x(5);ps=x(6);V=x(7);
u=V*cos(a)*cos(b);v=V*sin(b);w=V*sin(a)*cos(b);
n=u*cos(th)*cos(ps)+v*(sin(ph)*sin(th)*cos(ps)-cos(ph)*sin(ps))+w*(cos(ph)*sin(th)*cos(ps)+sin(ph)*sin(ps));
e=u*cos(th)*sin(ps)+v*(sin(ph)*sin(th)*sin(ps)+cos(ph)*cos(ps))+w*(cos(ph)*sin(th)*sin(ps)-sin(ph)*cos(ps));
chi=atan2(e,n);
end
