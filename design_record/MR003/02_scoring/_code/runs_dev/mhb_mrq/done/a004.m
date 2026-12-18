rg = [1061 1110; 1371 1450; 1597 1730; 1816 1832; 1893 1932; 2470 2500; 2888 2960];
out = strings(0, 1); for k = 1:size(rg, 1), out = [out; "=== FS 2026 v1.1 lines " + rg(k, 1) + "-" + rg(k, 2); L(rg(k, 1):rg(k, 2))]; end %#ok<AGROW>
out = [out; "=== FSAE 2027 V1 F.5.9 / F.5.12"; L2(1366:1388); L2(1421:1460)];
out = out(strlength(out) > 0); writelines(out, fullfile(RD, 'extract_rules.txt')); fprintf('%d lines\n', numel(out));
