rehash; diary off;
MSD='C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mass'; F2='C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\frame2';
load(fullfile(F2,'r6_inputs.mat')); B=load(fullfile(F2,'r6_baseline_for_mass_study.mat')); opt=struct('chain',true,'Sy',305,'aero',aeroO);
n=B.Mbase.allNodes; dh=(n.BT(3)-n.BB(3)+B.Mbase.tubes.B(1))-350; I5b=I5; I5b.S.bh.z1=I5.S.bh.z1-dh;
VAR={'D',I5,B.sel; 'N',I5b,[B.sel,{'noBhDiag'}]};
E=struct('tag',{},'var',{},'M0',{},'so',{},'r',{}); FX={'X','L','0'}; HP={[30 2],[]}; HN={'H30','stock'};
why=@(r) sprintf('f%d v%d%d%d z%d b%.2f p%d %s', r.fail, r.views, r.zeroModes, r.buck, r.pickFail, r.err(1:min(30,end)));
P=@(tag,r) fprintf('%-24s ok %d tube %.3f hot %2d m1 %.3f m2 %.3f K %6.1f pts1 %.3f pts2 %.3f | %s\n', tag, r.ok, r.tube_kg, r.hot, r.mass1, r.mass2, r.K, r.pts1, r.pts2, why(r));
t0=tic;
for h=1:2, for v=1:2
   Mb=msBuild(VAR{v,2},VAR{v,3},mounts0,B.legs); [Mt,so]=msTubes(Mb,HP{h},[]); Mt=msRemove(Mt,{'PT','CU'},'all');
   for f=1:3, for k=[1 0]
     if h==2 && ~k, continue, end
     M=Mt; if f==2, M=msRemove(M,{'BB','BF';'BF','F1_'},'keepL'); elseif f==3, M=msRemove(M,{'BB','BF';'BF','F1_'},'all'); end
     if ~k, M=msRemove(M,{'RK','F8'},'all'); end
     r=msEval(M,VAR{v,2},car5,LC5,opt,so); tag=sprintf('%s %s fx%s rkf8%d', VAR{v,1}, HN{h}, FX{f}, k);
     P(tag,r); r.gt=[]; E(end+1)=struct('tag',tag,'var',VAR{v,1},'M0',M,'so',so,'r',r); %#ok<SAGROW>
   end, end
end, end
fprintf('enum %.0f s\n', toc(t0));
[Mt,so]=msTubes(B.Mbase,[30 2],[]); Mh=msRemove(msRemove(Mt,{'PT','CU'},'all'),{'BB','BF';'BF','F1_'},'keepL');
r=msEval(msRemove(Mh,{'PL','F7'},'keepL'),I5,car5,LC5,opt,so); P('T PLF7 keepL',r);
r=msEval(msRemove(Mh,{'PL','F7'},'keepR'),I5,car5,LC5,opt,so); P('T PLF7 keepR',r);
r=msEval(msRemove(Mh,{'PL','F7'},'all'),I5,car5,LC5,opt,so); P('T PLF7 none',r);
r=msEval(msRemove(Mt,{'BB','BF';'BF','F1_'},'keepL'),I5,car5,LC5,opt,so); P('T PTCU kept, fxL',r);
r=msEval(msRemove(msRemove(Mt,{'PT','CU'},'all'),{'BB','BF';'BF','F1_'},'keepR'),I5,car5,LC5,opt,so); P('T fx keepR',r);
r=msEval(msRemove(Mh,{'CL','PB'},'all'),I5,car5,LC5,opt,so); P('T fxL -CLPB',r);
r=msEval(msRemove(Mh,{'RK','RK_'},'all'),I5,car5,LC5,opt,so); P('T fxL -RK-RK_',r);
try, R=bfeR3Solve(Mh,I5.S,struct('clear',false)); pt=R.pickupTest; fprintf('pickupTest vars: %s | rows %d\n', strjoin(pt.Properties.VariableNames,' '), height(pt)); disp(pt(~pt.pass,1:min(4,width(pt)))); catch e, disp(e.message); end
save(fullfile(MSD,'mass_enum.mat'),'E','I5b','dh');
