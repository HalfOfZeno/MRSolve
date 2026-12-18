rehash; diary off;
MSD='C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mass'; F2='C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\frame2';
load(fullfile(F2,'r6_inputs.mat')); B=load(fullfile(F2,'r6_baseline_for_mass_study.mat')); opt=struct('chain',true,'Sy',305,'aero',aeroO);
S=load(fullfile(MSD,'mass_cand.mat')); CN=S.CN; cb=S.cb; r0=S.r0; I5b=S.I5b; dh=S.dh;
G=load(fullfile(F2,'ie_revG_plenum.mat')); ko=ko5; ko.ie(19).P=G.PG;
hotOf=@(o) sum(o.Q.gtable.hotEnds(strcmp(o.Q.gtable.status,'gusset')));
P=@(tag,r) fprintf('%-30s ok %d f %d tube %.3f hot %2d m1 %.3f m2 %.3f K %6.1f pts1 %.3f pts2 %.3f v %d%d%d z %d buck %.2f pk %d\n', tag, r.ok, r.fail, r.tube_kg, r.hot, r.mass1, r.mass2, r.K, r.pts1, r.pts2, r.views, r.zeroModes, r.buck, r.pickFail);
t0=tic;
% min-mass ends of the removal front (hoop 30x2): floor X of the bulkhead bay out, RK-F8 out
VAR={'D',I5,B.sel; 'N',I5b,[B.sel,{'noBhDiag'}]};
for v=1:2
  Mb=msBuild(VAR{v,2},VAR{v,3},mounts0,B.legs); [Mt,so]=msTubes(Mb,[30 2],[]);
  M=msRemove(msRemove(msRemove(Mt,{'PT','CU'},'all'),{'BB','BF';'BF','F1_'},'all'),{'RK','F8'},'all');
  CN(end+1)=struct('name',sprintf('%s-H30 min-mass (no floor X, no RK-F8)',VAR{v,1}),'var',VAR{v,1},'I',VAR{v,2},'M0',M,'so',so,'r',[],'clear',[],'log',{{}}); %#ok<SAGROW>
end
for k=1:numel(CN)
  c=CN(k); [M,r,lg,cl]=msUpsweep(c.M0,c.I,car5,LC5,opt,c.so,ko,cb,4); P(c.name,r);
  lg=lg(~contains(lg,'REJECTED')); fprintf('   sweep+: %s\n', strjoin(lg,' | ')); fprintf('   clear ok %d min eng %.1f ie %.1f rear %.1f bad: %s\n', cl.ok, cl.minEng, cl.minIe, cl.minRear, cl.bad);
  try, [~,o2]=r6Size2(c.I,car5,r.Ms,LC5,opt); fprintf('   suite sizer fixed point: fail %d tube %.3f passes %d hot %d | %s\n', o2.fail,o2.tube_kg,o2.passes,hotOf(o2), r.tubeCount); catch e, fprintf('   fixed point err %s\n', e.message); end
  if ~isempty(lg) || k>4
    Tm=r.Ms.members; Tb=r0.Ms.members; kb=strcat(Tb.a,'-',Tb.b); s='';
    for j=1:height(Tm), if ismember(Tm.cls{j},{'plate','engine','hoop'}), continue, end, [tf,loc]=ismember([Tm.a{j} '-' Tm.b{j}],kb); if ~tf, s=[s sprintf('%s-%s new(%s); ',Tm.a{j},Tm.b{j},Tm.tube{j})]; elseif ~strcmp(Tm.tube{j},Tb.tube{loc}), s=[s sprintf('%s-%s %s>%s; ',Tm.a{j},Tm.b{j},Tb.tube{loc},Tm.tube{j})]; end, end %#ok<AGROW>
    km=strcat(Tm.a,'-',Tm.b); gone=kb(~ismember(kb,km) & ~ismember(Tb.cls,{'plate','engine'})); fprintf('   vs baseline (hoops aside): %s| removed: %s\n', s, strjoin(gone',' '));
    g=r.gt(strcmp(r.gt.status,'gusset'),:); fprintf('   gussets: %s\n', strjoin(strcat(g.member,'(',cellstr(num2str(g.hotEnds)),')')',' '));
  end
  r.gt=table2struct(r.gt); CN(k).M0=M; CN(k).r=r; CN(k).clear=cl; CN(k).log=[c.log, lg];
end
fprintf('%.0f s\n', toc(t0));
CANDN=CN; clearBase=cb; EN=load(fullfile(MSD,'mass_enum.mat')); ENUM=EN.E;
save(fullfile(MSD,'mass_cand.mat'),'CN','cb','r0','I5b','dh');
save(fullfile(MSD,'mass_results.mat'),'CANDN','clearBase','ENUM','-append');
w=whos('-file',fullfile(MSD,'mass_results.mat')); fprintf('mass_results.mat: %s\n', strjoin({w.name},' '));
