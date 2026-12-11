function [A,B,check]=f16_linearize(x0,u0,c)
% Central differences, then independent half-step convergence check.
hx=[1;1;.1;1e-5;1e-5;1e-5;.01;1e-5;1e-5;1e-5;1e-5;1e-5];
hu=[1;1e-3;1e-3;1e-3];
[A,B]=jacobian(1);[Ah,Bh]=jacobian(.5);
check.Arelative=norm(A-Ah,'fro')/max(1,norm(A,'fro'));
check.Brelative=norm(B-Bh,'fro')/max(1,norm(B,'fro'));
check.stepsX=hx;check.stepsU=hu;
assert(max(check.Arelative,check.Brelative)<1e-5,'F16:Jacobian','Derivative step convergence failed');
  function [a,b]=jacobian(s)
    a=zeros(12);b=zeros(12,4);
    for j=1:12,e=zeros(12,1);e(j)=hx(j)*s;a(:,j)=(f16_rhs(x0+e,u0,c)-f16_rhs(x0-e,u0,c))/(2*e(j));end
    for j=1:4,e=zeros(4,1);e(j)=hu(j)*s;b(:,j)=(f16_rhs(x0,u0+e,c)-f16_rhs(x0,u0-e,c))/(2*e(j));end
  end
end
