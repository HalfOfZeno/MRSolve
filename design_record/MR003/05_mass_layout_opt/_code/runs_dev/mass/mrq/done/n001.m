addpath('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mass');
MSD='C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mass';
F2='C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\frame2'; load(fullfile(F2,'r6_inputs.mat')); B=load(fullfile(F2,'r6_baseline_for_mass_study.mat'));
[Ms,o]=r6Size2(I5,car5,B.Mbase,LC5,struct('chain',true,'Sy',305,'aero',aeroO)); R=bfeR3Solve(Ms,I5.S,struct('clear',false));
fprintf('Ms: %s\n', strjoin(fieldnames(Ms)',' ')); fprintf('R: %s\n', strjoin(fieldnames(R)',' '));
fprintf('R.F: %s\n', strjoin(fieldnames(R.F)',' ')); fprintf('o: %s\n', strjoin(fieldnames(o)',' '));
fprintf('members vars: %s\n', strjoin(Ms.members.Properties.VariableNames,' '));
fprintf('B: %s\n', strjoin(fieldnames(B)',' '));
tn=fieldnames(Ms.tubes); for k=1:numel(tn), v=Ms.tubes.(tn{k}); fprintf('tube %s: %s\n', tn{k}, mat2str(v)); end
w=whos('-file',fullfile(MSD,'mass_results.mat')); for k=1:numel(w), fprintf('RESFILE %s %s %s\n', w(k).name, mat2str(w(k).size), w(k).class); end
w=whos('-file',fullfile(MSD,'mass_sets.mat')); for k=1:numel(w), fprintf('SETS %s %s %s\n', w(k).name, mat2str(w(k).size), w(k).class); end
w=whos('-file',fullfile(MSD,'mass_greedy.mat')); for k=1:numel(w), fprintf('GREEDY %s %s %s\n', w(k).name, mat2str(w(k).size), w(k).class); end
w=whos; fprintf('WS: %s\n', strjoin({w.name},' '));
% independent mass
F=R.F; isP=ismember(F.cls(:),{'plate','engine'}); tot=0; totL=0; cl=unique(F.cls(~isP)); 
ar=@(v) pi/4*(v(1)^2-(v(1)-2*v(2))^2);
mk=zeros(numel(F.L),1); for i=1:numel(F.L), if ~isP(i), mk(i)=F.L(i)*ar(Ms.tubes.(F.tube{i}))*7850e-9; end, end
fprintf('INDEP tube mass (F.L x A x 7850) %.4f kg over %.3f m, %d members; o.tube_kg %.4f\n', sum(mk), sum(F.L(~isP))/1000, nnz(~isP), o.tube_kg);
for k=1:numel(cl), q=strcmp(F.cls(:),cl{k}); fprintf('  cls %-18s n %2d L %.3f m  %.3f kg\n', cl{k}, nnz(q), sum(F.L(q))/1000, sum(mk(q))); end
fprintf('K %.2f fail %d zero %d\n', R.K, o.fail, R.zeroModes);
s=''; for i=1:numel(F.L), if ~isP(i), s=[s sprintf('%s|%s|%s|%.0f  ', F.lab{i}, F.cls{i}(1:min(4,end)), F.tube{i}, F.L(i))]; end, end
disp(s)
dbtype(which('bfeGussetCredit'),'1:30')
