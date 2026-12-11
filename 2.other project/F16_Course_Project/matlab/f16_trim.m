function [x0,u0,info]=f16_trim(c)
% Scaled, noninteractive trim; does not incorrectly force north velocity to zero.
% Measured high-fidelity tables are not perfectly symmetric at beta=0.
% Trim beta, aileron and rudder as well as longitudinal quantities.
options=optimoptions('lsqnonlin','Display','off','FunctionTolerance',1e-14,'StepTolerance',1e-13,'OptimalityTolerance',1e-12,'MaxFunctionEvaluations',1500);
[z,fval,~,exitflag]=lsqnonlin(@objective,[.5;0;-.2;.4;0;0],[-2;-1;-2.5;.1;-2.15;-3],[3;1;2.5;1.9;2.15;3],options);
[x0,u0]=state(z);dx=f16_rhs(x0,u0,c);
info.residual=dx([3 5 7:12]);info.cost=fval;info.exitflag=exitflag;
fprintf('Trim diagnostic: exit %d, cost %.3g, residual ',exitflag,fval);fprintf('%.3g ',info.residual);fprintf('\n');
assert(exitflag>0 && norm(info.residual,inf)<1e-6,'F16:Trim','Trim failed');
assert(all(u0>=c.lower & u0<=c.upper),'F16:Trim','Trim actuator limits exceeded');
  function [x,u]=state(z)
    al=z(1)*.1;be=z(2)*.1;
    x=[0;0;c.h0;0;al;-be;c.V0;al;be;0;0;0]; u=[z(4)*10000;z(3)*10;z(5)*10;z(6)*10];
  end
  function cost=objective(z)
    [x,u]=state(z);d=f16_rhs(x,u,c);
    cost=d(7:12)./[10;1;1;1;1;1];
  end
end
