function dx=f16_rhs(x,u,c)
% Complete nonlinear plant. Shares aero data, independently derives dynamics.
if strcmp(c.backend,'mex')
  persistent legacyFolder
  if isempty(legacyFolder)
    legacyFolder=fullfile(fileparts(mfilename('fullpath')),'legacy');
  end
  assert(c.massScale==1 && c.aeroScale==1,'F16:MEX','Uncertainty runs require MATLAB backend');
  % run_project sets cwd once, avoiding per-evaluation directory changes.
  y=nlplant([x;u;f16_lef(x);1]); dx=y(1:12);
  if c.correctCzq
    a=rad2deg(x(8));b=rad2deg(x(9));V=x(7);al=x(8);be=x(9);
    czL=f16_table('Cz_lef',a,b)-f16_table('Cz',a,b,0);
    delta=c.cbar/(2*V)*(f16_table('delta_CZq_lef',a)-czL)*(1-f16_lef(x)/25)*x(11);
    atm=f16_atmos(x(3),V); dw=atm(2)*c.S*delta/c.mass;
    U=V*cos(al)*cos(be); W=V*sin(al)*cos(be); vb=V*sin(be);
    dV=W*dw/V;
    dx(7)=dx(7)+dV;dx(8)=dx(8)+U*dw/(U^2+W^2);
    dx(9)=dx(9)-vb*dV/(V^2*cos(be));
    dx(11)=dx(11)+atm(2)*c.S*c.cbar*(c.xcgr-c.xcg)*delta/c.J(2,2);
  end
else
  [Fa,M]=f16_aero(x,u,c,~c.correctCzq);
  Fg=c.mass*c.massScale*c.g*[-sin(x(5));cos(x(5))*sin(x(4));cos(x(5))*cos(x(4))];
  dx=f16_rigidbody(x,Fa+[u(1);0;0]+Fg,M,c);
end
end
