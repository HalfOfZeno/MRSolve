% e033: r6p3b_final.mat - fill r63b.o.fail / nGusset / worst / passes from the issued FE (e031 left the r6.2 values in them)
F2 = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\frame2'; L = load(fullfile(F2, 'r6p3b_final.mat')); r63b = L.r63b; F6 = getfield(load('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\final\r6p3b_final.mat'), 'F6'); P = F6.P;
r62 = getfield(load(fullfile(F2, 'r6p2_final.mat')), 'r62'); fprintf('r62.o: fail %s nGusset %s worst %s passes %s plate_m %s\n', jsonencode(r62.o.fail), jsonencode(r62.o.nGusset), jsonencode(r62.o.worst), jsonencode(r62.o.passes), jsonencode(r62.o.plate_m));
gt = P.Q.gtable; isT = P.isT; r63b.o.fail = P.nFail; r63b.o.nGusset = P.hot; r63b.o.gusset_kg = P.gus; r63b.o.tube_kg = P.tube; [w, i] = max(gt.utilG .* isT);
if ischar(r62.o.worst) || isstring(r62.o.worst), r63b.o.worst = gt.member{i}; elseif isstruct(r62.o.worst), r63b.o.worst = struct('member', gt.member{i}, 'util', w); else, r63b.o.worst = w; end
r63b.o.passes = NaN; r63b.o.note = 'issued r6.3b: no r6Size2 passes (sizes as decided); front bosses pinned'; r63b.K = r63b.R.K; r63b.Kn = r63b.Rn.K;
save(fullfile(F2, 'r6p3b_final.mat'), 'r63b'); fprintf('r63b.o: fail %d nGusset %d worst %s %.3f tube %.3f gussets %.2f\n', r63b.o.fail, r63b.o.nGusset, gt.member{i}, w, r63b.o.tube_kg, r63b.o.gusset_kg);
