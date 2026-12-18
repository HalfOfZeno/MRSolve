f = which('frameFE'); disp(f); L = splitlines(string(fileread(f)));
ix = find(contains(L, 'elForce') | contains(L, 'tension') | contains(L, 'bending')); ix = unique(min(max(ix + (-1:1), 1), numel(L)));
for k = ix(:)', fprintf('%4d: %s\n', k, extractBefore(L(k) + " ", min(strlength(L(k)) + 1, 260))); end
disp(numel(L));
f = which('frameLoadCasesFE'); disp(f); L = splitlines(string(fileread(f)));
ix = find(contains(L, 'chain', 'IgnoreCase', true) | contains(L, 'DIFF')); for k = ix(:)', fprintf('%4d: %s\n', k, extractBefore(L(k) + " ", min(strlength(L(k)) + 1, 300))); end
Q = r61.o.Q; disp(Q.cases'); 
c = Q.info.cases; disp(fieldnames(c)'); try, disp(struct2table(c)), catch, end
disp(r61.I.src); 
K = ko5.rearKO; for k = 1:numel(K), P = K(k).P; fprintf('%-22s r=%g  X %.1f..%.1f  Y %.1f..%.1f  Z %.1f..%.1f\n', K(k).name, K(k).r, min(P(:,1)), max(P(:,1)), min(P(:,2)), max(P(:,2)), min(P(:,3)), max(P(:,3))); end
C = ko5.cloud; fprintf('cloud X %.1f..%.1f Y %.1f..%.1f Z %.1f..%.1f\n', min(C), max(C));
disp(fieldnames(ko5.ie)');
d = dir('C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\*'); for k = 1:numel(d), fprintf('%s %d\n', d(k).name, d(k).bytes); end
disp(mounts0); disp(r61.o.plate_m); disp(r61.o.gusset_kg); disp(r61.o.tube_kg);
d = dir('runs\_dev\frame2\*.m'); disp({d.name});
