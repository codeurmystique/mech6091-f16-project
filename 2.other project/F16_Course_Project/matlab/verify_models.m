function e=verify_models(d,c)
% Fresh comparison against untouched supplied nlplant binary, then corrected form.
here=pwd;restore=onCleanup(@()cd(here));cd(fullfile(fileparts(mfilename('fullpath')),'legacy'));
rng(6091);c.backend='matlab';errors=zeros(100,12);corrected=zeros(100,12);bug=zeros(100,12);
for k=1:100
 x=d.x0+[0;0;100*randn;deg2rad(randn);deg2rad(randn);deg2rad(randn);10*randn;deg2rad(randn);deg2rad(randn);deg2rad(randn);deg2rad(randn);deg2rad(randn)];
 u=d.u0+[100*randn;randn;randn;randn];
 y=nlplant([x;u;f16_lef(x);1]);c.correctCzq=false;a=f16_rhs(x,u,c);
 errors(k,:)=a'-y(1:12)';
 c.correctCzq=true;b=f16_rhs(x,u,c);cm=c;cm.backend='mex';ym=f16_rhs(x,u,cm);
 corrected(k,:)=b'-ym';bug(k,:)=b'-a';
end
e.raw_max_absolute=max(abs(errors),[],'all');e.corrected_max_absolute=max(abs(corrected),[],'all');
e.raw_per_state=max(abs(errors),[],1);e.bug_per_state=max(abs(bug),[],1);e.samples=100;
assert(e.raw_max_absolute<1e-8,'F16:Parity','Independent MATLAB model differs from supplied MEX');
assert(e.corrected_max_absolute<1e-8,'F16:Parity','Czq correction differs between backends');
% Short open-loop time-domain comparison at trim + elevator perturbation.
xc=d.x0;xm=xc;c.correctCzq=false;cm=c;cm.backend='mex';u=d.u0;u(2)=u(2)+.05;
for j=1:200
 xc=rk(xc,c);xm=rk(xm,cm);
end
e.open_loop_2s_state_difference=max(abs(xc-xm));
e.jacobian=d.jacobian;e.trim=d.trim;
fprintf('100-state parity: raw %.3g, corrected %.3g; open-loop 2 s %.3g\n',e.raw_max_absolute,e.corrected_max_absolute,e.open_loop_2s_state_difference);
 function next=rk(x,cc)
  dt=.01;k1=f16_rhs(x,u,cc);k2=f16_rhs(x+dt*k1/2,u,cc);k3=f16_rhs(x+dt*k2/2,u,cc);k4=f16_rhs(x+dt*k3,u,cc);next=x+dt*(k1+2*k2+2*k3+k4)/6;
 end
end
