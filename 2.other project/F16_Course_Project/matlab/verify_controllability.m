function verify_controllability()
folder=fileparts(mfilename('fullpath'));root=fileparts(folder);s=load(fullfile(root,'results/design.mat'));c=s.c;old=s.d;
d=f16_design(old.A,old.B,old.x0,old.u0,c);d.trim=old.trim;d.jacobian=old.jacobian;
assert(norm(d.Klon-old.Klon,inf)<1e-10 && norm(d.Klat-old.Klat,inf)<1e-10,'F16:Metadata','Controllability metadata update must not change controller gains');
assert(d.lonRank==9 && d.latRank==7,'F16:Controllability','Scaled PBH controllability fails');
save(fullfile(root,'results/design.mat'),'c','d');
file=fullfile(root,'results/design.json');v=jsondecode(fileread(file));v.lonRank=d.lonRank;v.latRank=d.latRank;v.lonControllability=d.lonControllability;v.latControllability=d.latControllability;v.Afull=d.A;v.Bfull=d.B;
writematrix(d.A,fullfile(root,'results','A_full.csv'));writematrix(d.B,fullfile(root,'results','B_full.csv'));
f=fopen(file,'w');fprintf(f,'%s',jsonencode(v,'PrettyPrint',true));fclose(f);
e=struct('lon',d.lonControllability,'lat',d.latControllability,'controller_gain_max_difference',max([abs(d.Klon-old.Klon),zeros(2,1)],[],'all'),'status','PASS');
f=fopen(fullfile(root,'results/controllability_verification.json'),'w');fprintf(f,'%s',jsonencode(e,'PrettyPrint',true));fclose(f);disp(e);
end
