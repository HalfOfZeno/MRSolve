function printRules(report)
%PRINTRULES Print a checkRules report to the command window.
if report.allPass, hdr = 'ALL GATED RULES PASS'; else, hdr = 'GATED RULES FAILED'; end
fprintf('\nFSAE Rules 2027 V1.0 check - %s (%d gated, %d failed)\n', hdr, report.nChecked, report.nFailed);
for k = 1:numel(report.rows)
    r = report.rows(k);
    if r.pass, st = 'PASS'; elseif strcmp(r.kind, 'info'), st = 'CHECK'; else, st = 'FAIL'; end
    nm = r.name; if numel(nm) > 72, nm = [nm(1:69) '...']; end
    fprintf('  %-5s %-22s %-72s %10.2f  (%s %.2f)\n', st, r.rule, nm, r.value, r.note, r.limit);
end
end
