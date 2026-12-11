function [F,M,C]=f16_aero(x,u,c,legacy)
% Independently assembled high-fidelity forces and moments from course data.
% Inputs u=[thrust_lbf elevator_deg aileron_deg rudder_deg].
if nargin<4,legacy=false;end
a=rad2deg(x(8)); b=rad2deg(x(9)); de=u(2); da=u(3)/21.5; dr=u(4)/30;
V=x(7); p=x(10); q=x(11); r=x(12); lef=f16_lef(x); dl=1-lef/25;
t=@f16_table;
cx=t('Cx',a,b,de); cz=t('Cz',a,b,de); cm=t('Cm',a,b,de);
cy=t('Cy',a,b); cn=t('Cn',a,b,de); cl=t('Cl',a,b,de);
cxL=t('Cx_lef',a,b)-t('Cx',a,b,0);
czL=t('Cz_lef',a,b)-t('Cz',a,b,0);
cmL=t('Cm_lef',a,b)-t('Cm',a,b,0);
cyL=t('Cy_lef',a,b)-cy;
cnL=t('Cn_lef',a,b)-t('Cn',a,b,0);
clL=t('Cl_lef',a,b)-t('Cl',a,b,0);
cyA=t('Cy_a20',a,b)-cy; cnA=t('Cn_a20',a,b)-t('Cn',a,b,0); clA=t('Cl_a20',a,b)-t('Cl',a,b,0);
cyAL=t('Cy_a20_lef',a,b)-t('Cy_lef',a,b)-cyA;
cnAL=t('Cn_a20_lef',a,b)-t('Cn_lef',a,b)-cnA;
clAL=t('Cl_a20_lef',a,b)-t('Cl_lef',a,b)-clA;
czqL=t('delta_CZq_lef',a); if legacy,czqL=czL;end
Cx=cx+cxL*dl+c.cbar/(2*V)*(t('CXq',a)+t('delta_CXq_lef',a)*dl)*q;
Cz=cz+czL*dl+c.cbar/(2*V)*(t('CZq',a)+czqL*dl)*q;
Cm=cm*t('eta_el',de)+Cz*(c.xcgr-c.xcg)+cmL*dl+c.cbar/(2*V)*(t('CMq',a)+t('delta_CMq_lef',a)*dl)*q+t('delta_Cm',a);
Cy=cy+cyL*dl+(cyA+cyAL*dl)*da+(t('Cy_r30',a,b)-cy)*dr+c.b/(2*V)*((t('CYr',a)+t('delta_CYr_lef',a)*dl)*r+(t('CYp',a)+t('delta_CYp_lef',a)*dl)*p);
Cn=cn+cnL*dl-Cy*(c.xcgr-c.xcg)*c.cbar/c.b+(cnA+cnAL*dl)*da+(t('Cn_r30',a,b)-t('Cn',a,b,0))*dr+c.b/(2*V)*((t('CNr',a)+t('delta_CNr_lef',a)*dl)*r+(t('CNp',a)+t('delta_CNp_lef',a)*dl)*p)+t('delta_CNbeta',a)*b;
Cl=cl+clL*dl+(clA+clAL*dl)*da+(t('Cl_r30',a,b)-t('Cl',a,b,0))*dr+c.b/(2*V)*((t('CLr',a)+t('delta_CLr_lef',a)*dl)*r+(t('CLp',a)+t('delta_CLp_lef',a)*dl)*p)+t('delta_CLbeta',a)*b;
C=[Cx;Cy;Cz;Cl;Cm;Cn]; atm=f16_atmos(x(3),V); qb=atm(2);
F=c.aeroScale*qb*c.S*C(1:3); M=c.aeroScale*qb*c.S*[c.b*Cl;c.cbar*Cm;c.b*Cn];
end
