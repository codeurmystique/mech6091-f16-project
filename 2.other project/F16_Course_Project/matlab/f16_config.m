function c=f16_config()
% Model units: ft, ft/s, lbf, slugs; attitude/rates rad; surfaces deg.
c.g=32.17; c.mass=636.94; c.S=300; c.b=30; c.cbar=11.32;
c.xcgr=.35; c.xcg=.30;
c.J=[9496 0 -982;0 55814 0;-982 0 63100];
c.h0=10000/.3048; c.V0=200/.3048; c.Ts=.02;
c.tau=[1;.0495;.0495;.0495];
c.lower=[1000;-25;-21.5;-30]; c.upper=[19000;25;21.5;30];
c.rate=[10000;60;80;120];
c.correctCzq=true; c.backend='matlab'; c.massScale=1; c.aeroScale=1;
c.seed=6091; c.noise=false; c.filter=false;
c.noiseStd=[2;2;1;deg2rad(.05);deg2rad(.05);deg2rad(.10);.5;deg2rad(.10);deg2rad(.10);deg2rad(.10);deg2rad(.10);deg2rad(.10)];
c.filterTau=.08; c.altStep=200/.3048; c.headingStep=deg2rad(10);
c.circleRadius=10000/.3048; c.rectSide=30000/.3048;
c.bankLimit=deg2rad(35); c.guidanceTime=8; c.rollTime=2;
c.name='step';
end
