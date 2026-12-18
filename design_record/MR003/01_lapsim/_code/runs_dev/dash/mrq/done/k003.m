od = fullfile(pwd,'runs','_dev','cadpack','ie_aero');
PG = q2.PG; ie = ko5.ie;
ie(19).P = PG;
% (b) muffler +30 Z, outlet +30, tail blend
ie(17).P(:,3) = ie(17).P(:,3) + 30;
ie(18).P(:,3) = ie(18).P(:,3) + 30;
n = size(ie(21).P,1); j = 1:10; ie(21).P(n-10+j,3) = ie(21).P(n-10+j,3) + 3*j';
% (c) reserve
for k=8:10, ie(k).status = 'reserve'; end
fprintf('muffler z range %g..%g; outlet P1 %s Pend %s; tail last %s (was %s); tail n-10 %s\n', min(ie(17).P(:,3)),max(ie(17).P(:,3)),mat2str(ie(18).P(1,:),6),mat2str(ie(18).P(end,:),6),mat2str(ie(21).P(end,:),6),mat2str(ko5.ie(21).P(end,:),6),mat2str(ie(21).P(n-10,:),6));
save(fullfile(od,'ie_revG.mat'),'ie');
% CSV
Tf = readtable(fullfile(pwd,'runs','_dev','frame2','MR003_ie_capsules_revF.csv'),'VariableNamingRule','preserve');
hv = convhulln(double(PG)); hv = unique(hv(:)); Hh = PG(hv,:);
fprintf('hull vertices %d\n', numel(hv));
fid = fopen(fullfile(od,'MR003_ie_capsules_revG.csv'),'w');
fprintf(fid,'name,kind,group,rides,status,r_mm,clr_frame_mm,clr_heat_shielded_mm,clr_fuel_mm,i,x,y,z\n');
f = @(v) strrep(sprintf('%.10g',v),'nan','NaN');
for k=1:numel(ie)
    e = ie(k); m = find(strcmp(Tf.name,e.name),1); grp = Tf.group{m};
    if k==19, P = Hh; else, P = e.P; end
    for i=1:size(P,1)
        fprintf(fid,'%s,%s,%s,%s,%s,%s,%s,%s,%s,%d,%s,%s,%s\n',e.name,e.kind,grp,e.rides,e.status,f(e.r(1)),f(e.clr(1)),f(e.clrHeat(1)),f(e.clrFuel(1)),i-1,f(round(P(i,1),2)),f(round(P(i,2),2)),f(round(P(i,3),2)));
    end
end
fclose(fid);
% clearance
ko = ko5; ko.ie = ie; Rc = bfeR3Solve(r61.Ms, r61.I.S, ko);
disp(fieldnames(Rc)'); C = Rc.clear; disp(class(C)); disp(size(C));
if istable(C), disp(C.Properties.VariableNames); disp(head(C,5)); elseif isstruct(C), disp(fieldnames(C)'); end
