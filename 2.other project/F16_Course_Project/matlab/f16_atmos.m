function a=f16_atmos(h,V)
% Exact atmosphere used in Russell course source (educational model).
tfac=1-.703e-5*h;
assert(tfac>0,'F16:Atmosphere','Altitude outside atmospheric model');
temp=519*tfac; if h>=35000,temp=390;end
rho=2.377e-3*tfac^4.14;
a=[V/sqrt(1.4*1716.3*temp);.5*rho*V^2;1715*rho*temp];
end
