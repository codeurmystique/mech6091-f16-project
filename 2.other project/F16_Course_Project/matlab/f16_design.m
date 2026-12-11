function d=f16_design(A,B,x0,u0,c)
% Fixed LQI design includes actuator lag. Guidance produces bank command.
d.x0=x0;d.u0=u0;d.A=A;d.B=B;
d.lon=[3 7 8 5 11]; d.lat=[9 4 10 12];
d.Alon=A(d.lon,d.lon);d.Blon=B(d.lon,1:2);
d.Alat=A(d.lat,d.lat);d.Blat=B(d.lat,3:4);
[d.Klon,d.lonPoles,d.lonRank,d.Qlon,d.Rlon,d.lonControllability]=gain(d.Alon,d.Blon,[1 2],c.tau(1:2),[400;30;.05;.05;.15;2000;5;1500;150], [2000;5]);
[d.Klat,d.latPoles,d.latRank,d.Qlat,d.Rlat,d.latControllability]=gain(d.Alat,d.Blat,2,c.tau(3:4),[.03;.15;.3;.3;8;8;.5],[8;8]);
d.Kxlon=d.Klon(:,1:7); d.Kilon=d.Klon(:,8:9);
d.Kxlat=d.Klat(:,1:6);d.Kilat=d.Klat(:,7);
d.fullClosedLoopPoles=[d.lonPoles;d.latPoles];
  function [K,poles,rk,Q,R,proof]=gain(a,b,outputs,tau,scales,umax)
    n=size(a,1);m=size(b,2);C=zeros(numel(outputs),n);for k=1:numel(outputs),C(k,outputs(k))=1;end
    af=[a b;zeros(m,n) -diag(1./tau)];bf=[zeros(n,m);diag(1./tau)];
    cf=[C zeros(size(C,1),m)]; aa=[af zeros(n+m,size(C,1));-cf zeros(size(C,1))];bb=[bf;zeros(size(C,1),m)];
    Q=diag(1./scales.^2);R=diag(1./umax.^2);
    % Avoid interpreting the ill-conditioned unscaled controllability powers.
    proof.raw_power_matrix_rank=rank(ctrb(aa,bb));
    scale=diag(1./scales);as=scale*aa/scale;bs=scale*bb*diag(umax);
    modes=eig(as);ranks=zeros(size(modes));smallest=zeros(size(modes));
    for j=1:numel(modes),test=[modes(j)*eye(size(as))-as bs];ranks(j)=rank(test);sing=svd(test);smallest(j)=sing(end);end
    rk=min(ranks);proof.scaled_PBH_rank=rk;proof.minimum_PBH_singular_value=min(smallest);
    proof.method='PBH ranks at all open-loop augmented eigenvalues after state/input scaling';
    [K,~,poles]=lqr(aa,bb,Q,R);
    assert(max(real(poles))<0,'F16:Controller','Unstable closed-loop design');
  end
end
