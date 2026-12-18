rehash; diary off;
MSD='C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mass'; F2='C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\frame2';
load(fullfile(F2,'r6_inputs.mat')); B=load(fullfile(F2,'r6_baseline_for_mass_study.mat')); opt=struct('chain',true,'Sy',305,'aero',aeroO);
n=B.Mbase.allNodes; dh=(n.BT(3)-n.BB(3)+B.Mbase.tubes.B(1))-350; I5b=I5; I5b.S.bh.z1=I5.S.bh.z1-dh;
G=load(fullfile(F2,'ie_revG_plenum.mat')); ko=ko5; ko.ie(19).P=G.PG;
r0=msEval(B.Mbase,I5,car5,LC5,opt); cb=msClear(r0.Ms,I5,ko,[]); fprintf('baseline: tube %.3f hot %d m2 %.3f K %.1f pts2 %.3f | clear neg: %s\n', r0.tube_kg,r0.hot,r0.mass2,r0.K,r0.pts2,cb.neg);
VAR={'D',I5,B.sel; 'N',I5b,[B.sel,{'noBhDiag'}]}; HP={[30 2],[]}; HN={'H30','stock'};
ar=@(v) pi/4*(v(1)^2-(v(1)-2*v(2))^2); hotOf=@(o) sum(o.Q.gtable.hotEnds(strcmp(o.Q.gtable.status,'gusset')));
P=@(tag,r) fprintf('%-26s ok %d f %d tube %.3f hot %2d m1 %.3f m2 %.3f K %6.1f pts1 %.3f pts2 %.3f v %d%d%d z %d buck %.2f pk %d\n', tag, r.ok, r.fail, r.tube_kg, r.hot, r.mass1, r.mass2, r.K, r.pts1, r.pts2, r.views, r.zeroModes, r.buck, r.pickFail);
CN=struct('name',{},'var',{},'I',{},'M0',{},'so',{},'r',{},'clear',{},'log',{}); t0=tic;
for h=1:2, for v=1:2
  Mb=msBuild(VAR{v,2},VAR{v,3},mounts0,B.legs); [Mt,so]=msTubes(Mb,HP{h},[]); Mt=msRemove(Mt,{'PT','CU'},'all');
  ML=msRemove(Mt,{'BB','BF';'BF','F1_'},'keepL'); MR=msRemove(Mt,{'BB','BF';'BF','F1_'},'keepR');
  rL=msEval(ML,VAR{v,2},car5,LC5,opt,so); rR=msEval(MR,VAR{v,2},car5,LC5,opt,so);
  if rR.ok && (~rL.ok || rR.pts2>rL.pts2), M=MR; fx='BB_-BF-F1 kept'; else, M=ML; fx='BB-BF-F1_ kept'; end
  nm=sprintf('%s-%s (%s)', VAR{v,1}, HN{h}, fx);
  [M,r,lg,cl]=msUpsweep(M,VAR{v,2},car5,LC5,opt,so,ko,cb,2); P(nm,r);
  fprintf('   sweep: %s\n', strjoin(lg,' | ')); fprintf('   clear ok %d min eng %.1f ie %.1f rear %.1f neg: %s bad: %s\n', cl.ok, cl.minEng, cl.minIe, cl.minRear, cl.neg, cl.bad);
  R=bfeR3Solve(r.Ms,VAR{v,2}.S,struct('clear',false)); Fq=R.F; isP=ismember(Fq.cls(:),{'plate','engine'}); mi=0; for i=1:numel(Fq.L), if ~isP(i), mi=mi+Fq.L(i)*ar(r.Ms.tubes.(Fq.tube{i}))*7850e-9; end, end
  try, [~,o2]=r6Size2(VAR{v,2},car5,r.Ms,LC5,opt); fp=sprintf('suite sizer fixed point: fail %d tube %.3f passes %d hot %d', o2.fail,o2.tube_kg,o2.passes,hotOf(o2)); catch e, fp=['fixed point err ' e.message]; end
  fprintf('   indep tube %.3f kg, %.2f m, K %.1f | %s | %s\n', mi, sum(Fq.L(~isP))/1000, R.K, fp, r.tubeCount);
  Tm=r.Ms.members; Tb=r0.Ms.members; kb=strcat(Tb.a,'-',Tb.b); s='';
  for j=1:height(Tm), if ismember(Tm.cls{j},{'plate','engine'}), continue, end, [tf,loc]=ismember([Tm.a{j} '-' Tm.b{j}],kb); if ~tf, s=[s sprintf('%s-%s new(%s); ',Tm.a{j},Tm.b{j},Tm.tube{j})]; elseif ~strcmp(Tm.tube{j},Tb.tube{loc}) || ~strcmp(Tm.mirror{j},Tb.mirror{loc}), s=[s sprintf('%s-%s %s>%s%s; ',Tm.a{j},Tm.b{j},Tb.tube{loc},Tm.tube{j},repmat(' (one side)',1,~strcmp(Tm.mirror{j},Tb.mirror{loc})))]; end, end %#ok<AGROW>
  km=strcat(Tm.a,'-',Tm.b); gone=kb(~ismember(kb,km) & ~ismember(Tb.cls,{'plate','engine'})); fprintf('   vs baseline: %s| removed: %s\n', s, strjoin(gone',' '));
  g=r.gt(strcmp(r.gt.status,'gusset'),:); fprintf('   gussets: %s\n', strjoin(strcat(g.member,'(',cellstr(num2str(g.hotEnds)),')')',' '));
  r.gt=table2struct(r.gt); CN(end+1)=struct('name',nm,'var',VAR{v,1},'I',VAR{v,2},'M0',M,'so',so,'r',r,'clear',cl,'log',{lg}); %#ok<SAGROW>
end, end
fprintf('%.0f s\n', toc(t0)); save(fullfile(MSD,'mass_cand.mat'),'CN','cb','r0','I5b','dh');
