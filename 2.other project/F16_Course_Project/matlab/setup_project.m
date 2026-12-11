function [c,d]=setup_project()
% Call once from any folder. The original MEX needs cwd at legacy data folder.
folder=fileparts(mfilename('fullpath'));addpath(folder);addpath(fullfile(folder,'legacy'));
c=f16_config();[x0,u0,trim]=f16_trim(c);[A,B,jac]=f16_linearize(x0,u0,c);d=f16_design(A,B,x0,u0,c);
d.trim=trim;d.jacobian=jac;
root=fileparts(folder);save(fullfile(root,'results/design.mat'),'c','d');
fprintf('Trim alpha=%.8f deg, elevator=%.8f deg, thrust=%.4f lbf; max residual=%.3g\n',rad2deg(x0(8)),u0(2),u0(1),norm(trim.residual,inf));
fprintf('Closed-loop pole real parts: lon max %.5f, lat max %.5f\n',max(real(d.lonPoles)),max(real(d.latPoles)));
end
