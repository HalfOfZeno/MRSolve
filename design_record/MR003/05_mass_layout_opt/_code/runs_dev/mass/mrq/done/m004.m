rehash; addpath(MS);
Mb = msBuild(I5, B.sel, mounts0, B.legs);
fprintf('msBuild == B.Mbase: members %d, nodes %d, tubes %d, allNodes %d, views %d, hosts %d\n', isequal(Mb.members, B.Mbase.members), isequal(Mb.nodes, B.Mbase.nodes), isequal(Mb.tubes, B.Mbase.tubes), isequal(Mb.allNodes, B.Mbase.allNodes), isequal(Mb.views, B.Mbase.views), isequal(Mb.hosts, B.Mbase.hosts));
tic; r0 = msEval(B.Mbase, I5, car5, LC5, opt); t0 = toc; msRow('baseline (msSize = r6Size2)', r0); fprintf('  %.1f s; resid %.2e; %s\n', t0, r0.resid, r0.tubeCount);
fprintf('  identical to r6Size2 result: tubes %d, tube_kg diff %.2e\n', isequal(r0.Ms.members.tube, Ms.members.tube), r0.tube_kg - o.tube_kg);
tic; r1 = msEval(B.Mbase, I5, car5, LC5, opt, struct('oneRung', true)); t1 = toc; msRow('baseline, one rung per pass', r1, r0); fprintf('  %.1f s; %s\n', t1, r1.tubeCount);
% which rows changed in each sizing
T0 = B.Mbase.members; 
for k = 1:height(T0)
    a = r0.Ms.members.tube{k}; b = r1.Ms.members.tube{k};
    if ~strcmp(T0.tube{k}, a) || ~strcmp(T0.tube{k}, b), fprintf('  row %-4s-%-4s (%s, %s): base %s -> r6Size2 %s | oneRung %s\n', T0.a{k}, T0.b{k}, T0.mirror{k}, T0.cls{k}, T0.tube{k}, a, b); end
end
g = r1.gt(strcmp(r1.gt.status, 'gusset'), :); disp(g);
% tube candidates vs FS 2027 T 3.2.1 Table 2 (values read from the rules PDF: hoops t 2.0 / A 173 / I 11320; B-class t 1.2 / A 119 / I 8509; C-class t 1.2 / A 91 / I 6695)
cand = [31.75 2.1082; 25.4 2.413; 25 2.5; 26.9 2.3; 28.575 2.1082; 30 2.0; 28 2.0; 26.9 2.0; 28 2.5; 31.75 1.651; 31.75 1.2446; 30 1.5; 30 1.2; 32 1.2; 28 1.5; 25.4 1.651; 25.4 1.2446; 25 1.5; 26 1.2; 25 1.2; 28 1.2; 26.9 1.2; 22.225 1.651; 22.225 1.2446; 19.05 0.889; 19.05 1.2446; 15.875 0.889; 16 1.0; 12.7 0.889; 12.7 0.7112; 14 1.0; 12 1.0; 15 1.0];
req = [2.0 173 11320; 1.2 119 8509; 1.2 91 6695];
fprintf('%-16s %7s %8s %9s %7s | hoop  B-cls C-cls\n', 'tube', 'kg/m', 'A mm2', 'I mm4', 'Z mm3');
for k = 1:size(cand, 1)
    D = cand(k, 1); t = cand(k, 2); d = D - 2 * t; A = pi / 4 * (D^2 - d^2); Ix = pi / 64 * (D^4 - d^4);
    ok = [t A Ix] >= req - 1e-9; ok = all(ok, 2)';
    fprintf('%7.3f x %-6.3f %7.3f %8.2f %9.1f %7.1f |  %d     %d     %d\n', D, t, A * 7.85e-3, A, Ix, Ix / (D / 2), ok(1), ok(2), ok(3));
end
which bfeTriangulation
which bfeSolveTorsion
RES = struct('name', {}, 'r', {}); RES(end+1) = struct('name', 'baseline', 'r', r0); RES(end+1) = struct('name', 'baseline oneRung', 'r', r1);
save(fullfile(MS, 'mass_results.mat'), 'RES');
