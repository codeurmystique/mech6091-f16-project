function lef=f16_lef(x)
% Quasi-steady LEF schedule; dynamic LEF is a documented extension.
a=f16_atmos(x(3),x(7));
lef=min(25,max(0,1.45+1.38*rad2deg(x(8))-9.05*a(2)/a(3)));
end
