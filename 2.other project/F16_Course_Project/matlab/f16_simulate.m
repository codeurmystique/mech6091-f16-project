function result=f16_simulate(d,c,T,linear)
% Sampled autopilot at 50 Hz with zero-order hold and RK4 nonlinear integration.
% Noise is one independent sample per controller tick, never per solver call.
rng(c.seed,'twister'); t=(0:c.Ts:T)';n=numel(t);
x=d.x0;a=d.u0;z=zeros(3,1);xf=x;
X=zeros(n,12);U=zeros(n,4);Cmd=U;Ref=zeros(n,5);Z=zeros(n,3);
for k=1:n
 measured=x;if c.noise,measured=measured+c.noiseStd.*randn(12,1);end
 if c.filter
  coeff=c.Ts/(c.filterTau+c.Ts);delta=measured-xf;
  delta(4:6)=atan2(sin(delta(4:6)),cos(delta(4:6)));xf=xf+coeff*delta;measured=xf;
 end
 ref=f16_reference(t(k),measured,c);
 [cmd,zdot]=f16_control(measured,a,z,ref,d,c);
 X(k,:)=x';U(k,:)=a';Cmd(k,:)=cmd';Ref(k,:)=ref';Z(k,:)=z';
 if k<n
  z=z+c.Ts*zdot; y=[x;a];substeps=1;if isfield(c,'substeps'),substeps=c.substeps;end
  h=c.Ts/substeps;
  for sub=1:substeps
   k1=plant(y);k2=plant(y+h*k1/2);k3=plant(y+h*k2/2);k4=plant(y+h*k3);
   y=y+h*(k1+2*k2+2*k3+k4)/6;
  end
  x=y(1:12);a=min(c.upper,max(c.lower,y(13:16)));
 end
end
result=struct('name',c.name,'linear',linear,'t',t,'x',X,'u',U,'cmd',Cmd,'ref',Ref,'z',Z,'config',c);
  function dy=plant(y)
   xx=y(1:12);aa=y(13:16);
   if linear
    dx=d.A*(xx-d.x0)+d.B*(aa-d.u0);
    % Navigation is a moving equilibrium: add the trim translation.
    f0=f16_rhs(d.x0,d.u0,c);dx=dx+f0;
   else,dx=f16_rhs(xx,aa,c);end
   dy=[dx;f16_actuator(aa,cmd,c)];
  end
end
