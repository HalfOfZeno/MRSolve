R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0);
fprintf('pid %d, ShowFigureWindows %d, version %s\n', feature('getpid'), feature('ShowFigureWindows'), version);
S = RunStore(); T = S.list(); fprintf('%d runs\n', height(T));
for k = 1:height(T)
    try
        R = S.run(T.runId{k}); st = R.stages; d = st(ismember({st.status}, {'done','cached','gateFailed','failed'}));
        s = ''; for j = 1:numel(d), s = [s sprintf('%s:%s ', d(j).name, d(j).status)]; end %#ok<AGROW>
        fprintf('%s %-9s %-8s %-10s | %s\n', T.runId{k}, T.solveline{k}, T.specId{k}, T.status{k}, s);
    catch e, fprintf('%s ERR %s\n', T.runId{k}, e.message); end
end
[~, g] = system('git -C "C:\Users\yoges\Documents\FSAE_SimSuite" status --short'); disp(g);
L = load(fullfile(R0,'runs','_dev','frame2','r6p2_final.mat')); r62 = L.r62; disp(fieldnames(r62)');
f = fieldnames(r62); for k = 1:numel(f), v = r62.(f{k}); fprintf('%-8s %s %s\n', f{k}, class(v), mat2str(size(v))); end
disp('--- Ms'); disp(r62.Ms); disp('--- Ms.members head'); disp(head(r62.Ms.members, 8)); disp(r62.Ms.tubes);
disp('--- o'); disp(r62.o); disp('--- o.Q'); disp(r62.o.Q); disp('--- gtable'); disp(head(r62.o.Q.gtable, 8));
disp('--- R'); disp(r62.R); disp('--- Rn'); disp(r62.Rn);
disp('--- I'); disp(r62.I);
fprintf('hot %g tubeKg %g\n', r62.hot, r62.tubeKg); disp(size(r62.gq));
w = whos('-file', fullfile(R0,'runs','_dev','cadpack','frame','r6p2_export_inputs.mat')); for k=1:numel(w), fprintf('%s %s %s\n', w(k).name, w(k).class, mat2str(w(k).size)); end
