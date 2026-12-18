fprintf('alive %s\n', datestr(now));
fprintf('have Ms %d, o %d, B %d, I5 %d\n', exist('Ms','var'), exist('o','var'), exist('B','var'), exist('I5','var'));
n = Ms.allNodes; fprintf('BB %s  BT %s\n', mat2str(n.BB, 6), mat2str(n.BT, 6));
fprintf('bulkhead overall: width %.3f mm, height %.3f mm (tube B OD %.3f)\n', 2*n.BB(2) + Ms.tubes.B(1), (n.BT(3) - n.BB(3)) + Ms.tubes.B(1), Ms.tubes.B(1));
R = bfeR3Solve(Ms, I5.S, struct('clear', false)); disp(R.pickupTest); disp(R.warn); disp(R.viewFree);
S2 = load(fullfile(F2,'r6_search2.mat')); T2 = S2.T; disp(S2.items); disp(T2(1:15, 1:9));
j = T2.fail == 0 & T2.mech == 0 & T2.K >= 749; Tl = sortrows(T2(j,:), 'tube_kg'); Tl.m = Tl.tube_kg + Tl.gusset_kg; Tl = sortrows(Tl, 'm'); disp(Tl(1:15, [1 3 4 5 6 11]));
fprintf('search2: %d sets, %d feasible, min mass %.3f\n', height(T2), nnz(j), min(Tl.m));
i0 = find(strcmp(T2.set, 'PTCU+F1x')); disp(T2(i0, 1:9));
