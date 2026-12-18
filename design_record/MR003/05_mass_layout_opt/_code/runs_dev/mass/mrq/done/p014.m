c12 = fileread('runs\_dev\mass\mrq\done\p012.m'); c12 = strrep(c12, 'disc(EL, 20, 36), disc(EC, 20, 36)]', 'disc(EL, 17, 36), disc(EC, 20, 36)]'); T12 = evalc('eval(c12)');
L = splitlines(string(T12)); disp(char(L(startsWith(L, "CLR") | startsWith(L, "outline") | startsWith(L, "CSV"))));
cp = ED.cp; C3 = ko5.cloud; fprintf('plate area %.0f mm2, mass (D14 engine holes) %.3f kg\n', cp.area, cp.mass(2));
P = C3(isinterior(cp.pg0, C3(:, 1), C3(:, 3)) & C3(:, 2) > 76.5 & C3(:, 2) < 130, :); fprintf('engine points inside the outline, 76.5 < Y < 130: %d\n', size(P, 1));
d = hypot(C3(:, 1) - cp.EL(1), C3(:, 3) - cp.EL(2)); m = C3(:, 2) > 74 & C3(:, 2) < 100 & d > 15 & d < 40; fprintf('nearest engine point to the EL axis in the plate/bolt-head Y band (74..100): r = %.1f mm\n', min(d(m)));
