function gate = checkRulesGate(vp, sweepF, sweepR, pkgF)
%CHECKRULESGATE Wraps checkFSAERulesCompliance.m's itemized report into a
%   single hard PASS/FAIL gate, for screening candidate chassis geometries
%   (see main/compareChassisCandidates.m) - a candidate that fails ANY rule
%   this tool can actually evaluate is disqualified outright, not just
%   flagged for later review. Only the numerically-CHECKED rules count
%   toward the gate - the informational-only row (lowest linkage point,
%   explicitly NOT a rules check - see checkFSAERulesCompliance.m's header)
%   is excluded, since it has no pass/fail rule to gate on.
%
%   Rules gated on (V1.0, see checkFSAERulesCompliance.m for full text):
%     V.1.2   Wheelbase >= 1525 mm
%     V.1.3.2 Smaller track >= 75% of the larger track
%     V.3.1.1 Usable minimum wheel travel >= 50 mm (front AND rear), and
%             each damper compresses in bump (operational suspension)
%     V.1.4.2 Lower Side Impact Structure <= 90 mm above ground (chassis input)
%
%   Returns gate with fields:
%     allPass      - true iff every checked rule passed
%     nChecked     - how many rules were actually gated on
%     nFailed      - how many of those failed
%     failReasons  - cell array of one-line human-readable strings, one per
%                    failed rule (empty if allPass)
%     report       - the full underlying report struct array, for anyone
%                    who wants the raw numbers too
report = checkFSAERulesCompliance(vp, sweepF, sweepR, pkgF);
isInformational = strcmp({report.rule}, 'N/A (informational only)');
checked = report(~isInformational);

gate = struct();
gate.allPass = all([checked.pass]);
gate.nChecked = numel(checked);
gate.nFailed = sum(~[checked.pass]);

failedIdx = find(~[checked.pass]);
reasons = cell(1, numel(failedIdx));
for k = 1:numel(failedIdx)
    r = checked(failedIdx(k));
    reasons{k} = sprintf('%s %s: %.2f (%s %.2f)', r.rule, r.name, r.value, r.note, r.limit);   % e.g. "(mm, must be >= 1525.00)" 
end
gate.failReasons = reasons;
gate.report = report;
end
