rehash; diary off;
MSD='C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mass'; F2='C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\frame2';
w=whos('-file',fullfile(F2,'r6_inputs.mat')); fprintf('r6_inputs: %s\n', strjoin({w.name},' '));
load(fullfile(F2,'r6_inputs.mat')); B=load(fullfile(F2,'r6_baseline_for_mass_study.mat'));
opt=struct('chain',true,'Sy',305,'aero',aeroO); rho=7850e-9; ar=@(v) pi/4*(v(1)^2-(v(1)-2*v(2))^2);
try, fprintf('msBuild == Mbase: %d\n', isequal(msBuild(I5,B.sel,mounts0,B.legs), B.Mbase)); catch e, fprintf('msBuild check err %s\n', e.message); end
hotOf=@(o) sum(o.Q.gtable.hotEnds(strcmp(o.Q.gtable.status,'gusset')));
% V2a hoop 30x2 with the suite sizer only
M=B.Mbase; M.tubes.H=[30 2]; M.members.tube(strcmp(M.members.cls,'hoop'))={'H'};
try, [Ms,o]=r6Size2(I5,car5,M,LC5,opt); R=bfeR3Solve(Ms,I5.S,struct('clear',false));
fprintf('V2a H30 r6Size2: fail %d tube %.3f gus %.2f hot %d K %.1f zm %d | m005: tube 29.603 gus 1.16 (29) K 1090.8\n', o.fail,o.tube_kg,o.gusset_kg,hotOf(o),R.K,R.zeroModes); catch e, fprintf('V2a err %s\n', e.message); end
% V2b floor X of the bulkhead bay removed, own row deletion
M=B.Mbase; q=(strcmp(M.members.a,'BB')&strcmp(M.members.b,'BF'))|(strcmp(M.members.a,'BF')&strcmp(M.members.b,'F1_')); fprintf('V2b rows removed %d\n', nnz(q)); M.members(q,:)=[];
try, [Ms,o]=r6Size2(I5,car5,M,LC5,opt); R=bfeR3Solve(Ms,I5.S,struct('clear',false));
fprintf('V2b noFloorXbb r6Size2: fail %d tube %.3f gus %.2f hot %d K %.1f zm %d | m005: tube 29.752 gus 1.04 (26) K 897.2\n', o.fail,o.tube_kg,o.gusset_kg,hotOf(o),R.K,R.zeroModes); catch e, fprintf('V2b err %s\n', e.message); end
% V2c small tube 12.7x0.711, one rung
[M,so]=msTubes(B.Mbase,[],[12.7 0.711]); r=msEval(M,I5,car5,LC5,opt,so);
F=r.Ms; R=bfeR3Solve(r.Ms,I5.S,struct('clear',false)); Fq=R.F; isP=ismember(Fq.cls(:),{'plate','engine'}); mi=0; for i=1:numel(Fq.L), if ~isP(i), mi=mi+Fq.L(i)*ar(r.Ms.tubes.(Fq.tube{i}))*rho; end, end
fprintf('V2c S12.7x0.711 oneRung: ok %d fail %d tube %.3f (indep %.3f) hot %d K %.1f (R.K %.1f) buck %.2f | m005: tube 29.017 37 ends K 980.0\n', r.ok,r.fail,r.tube_kg,mi,r.hot,r.K,R.K,r.buck);
try, [Ms2,o2]=r6Size2(I5,car5,r.Ms,LC5,opt); fprintf('   suite sizer on the sized model: fail %d tube %.3f passes %d hot %d (fixed point = same tube kg)\n', o2.fail,o2.tube_kg,o2.passes,hotOf(o2)); catch e, fprintf('   fixed-point err %s\n', e.message); end
% single-removal sweep, stock ladder, one rung
[M0,so0]=msTubes(B.Mbase,[],[]); rA=msEval(M0,I5,car5,LC5,opt,so0);
fprintf('REF stock oneRung: ok %d tube %.3f hot %d m2 %.3f K %.1f pts2 %.3f\n', rA.ok,rA.tube_kg,rA.hot,rA.mass2,rA.K,rA.pts2);
T=M0.members; nr=find(ismember(T.cls,{'non-primary','stiffness','strength','mount'}));
for i=nr'
    M=M0; M.members(i,:)=[]; rr=msEval(M,I5,car5,LC5,opt,so0);
    if isempty(rr.err), why=sprintf('f%d v%d%d%d z%d b%.2f p%d', rr.fail, rr.views, rr.zeroModes, rr.buck, rr.pickFail); else, why=['ERR ' rr.err(1:min(40,end))]; end
    fprintf('RM %-8s %-4s %s m%s: ok %d dkg2 %+.3f dK %+7.1f dpts2 %+.3f | %s\n', [T.a{i} '-' T.b{i}], T.cls{i}(1:4), T.tube{i}, T.mirror{i}, rr.ok, rr.mass2-rA.mass2, rr.K-rA.K, rr.pts2-rA.pts2, why);
end
% rule-class members that the rule text does not require: M1-CL, CL-CU as non-rule, start at N
M=M0; q=(strcmp(M.members.a,'M1')&strcmp(M.members.b,'CL'))|(strcmp(M.members.a,'CL')&strcmp(M.members.b,'CU')); fprintf('reclass rows %d (cls %s)\n', nnz(q), strjoin(unique(M.members.cls(q))',','));
M.members.cls(q)={'non-primary'}; M.members.tube(q)={'N'}; rr=msEval(M,I5,car5,LC5,opt,so0); j=find(q)';
fprintf('RECLASS M1-CL, CL-CU -> non-rule N: ok %d f %d tube %.3f hot %d dkg2 %+.3f dK %+.1f dpts2 %+.3f v %d%d%d sized %s %s %s\n', rr.ok, rr.fail, rr.tube_kg, rr.hot, rr.mass2-rA.mass2, rr.K-rA.K, rr.pts2-rA.pts2, rr.views, rr.Ms.members.tube{j(1)}, rr.Ms.members.tube{j(end)}, rr.err);
for nm={'M1-CL','CL-CU','M8-CU'}, p=strsplit(nm{1},'-'); M=M0; q=(strcmp(M.members.a,p{1})&strcmp(M.members.b,p{2})); M.members(q,:)=[]; rr=msEval(M,I5,car5,LC5,opt,so0);
 fprintf('RM rule-class %s: ok %d f %d v %d%d%d z %d dkg2 %+.3f dK %+.1f dpts2 %+.3f p%d %s\n', nm{1}, rr.ok, rr.fail, rr.views, rr.zeroModes, rr.mass2-rA.mass2, rr.K-rA.K, rr.pts2-rA.pts2, rr.pickFail, rr.err); end
