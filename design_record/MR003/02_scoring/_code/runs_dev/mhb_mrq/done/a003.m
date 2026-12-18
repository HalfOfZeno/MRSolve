L = readlines(fullfile(RD, 'FS-Rules_2026_v1.1.txt')); L = strtrim(regexprep(L, '\s+', ' '));
hd = find(~cellfun(@isempty, regexp(cellstr(L), '^(T ?\d+\.\d+|T ?\d+) [A-Z][A-Za-z ,\-/]+$', 'once')));
for j = hd', if startsWith(L(j), {'T3', 'T 3', 'T10', 'T 10', 'T1 ', 'T 1 ', 'T5', 'T 5', 'T2', 'T 2'}), fprintf('%d: %s\n', j, L(j)); end, end
q = find(contains(L, {'bolted', 'Bolted', 'removable', 'non-welded', 'edge distance', 'positive locking', 'Critical fastener', 'critical fastener', '30 kN', 'capping', 'lug'}));
fprintf('--- keyword lines\n'); for j = q', fprintf('%d: %s\n', j, L(j)); end
L2 = readlines(fullfile(RD, 'FSAE_Rules_2027_V1.txt')); L2 = strtrim(regexprep(L2, '\s+', ' '));
q = find(contains(L2, {'F.5.10', 'Double Lug', 'Sleeved Butt', 'Mechanically Attached', 'F.5.9 '})); fprintf('--- FSAE lines\n'); for j = q', fprintf('%d: %s\n', j, L2(j)); end
