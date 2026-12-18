function nvPrintSet(Rs, labels, iBase)
%NVPRINTSET Table of nvScoreSet results with deltas against Rs{iBase} (SHADOW runs/_dev/novel, 20 Nov 2026).
if nargin < 3, iBase = 1; end
b = Rs{iBase};
fprintf('%-34s | %7s %7s %7s %7s | %8s %8s %8s | %7s %7s %7s | %9s | %s\n', 'variant', 'accel', 'skid', 'AX', 'END', 'uncapped', 'capped', 'stretch', 'd unc', 'd cap', 'd str', 'bars', 'ayScale k(V)');
for k = 1:numel(Rs)
    r = Rs{k};
    if ~r.ok, fprintf('%-34s | FAILED: %s\n', labels{k}, r.err); continue, end
    if isstruct(r.ayScale), ks = mat2str(round(r.ayScale.k, 4)); else, ks = mat2str(round(r.ayScale, 4)); end
    fprintf('%-34s | %7.3f %7.3f %7.3f %7.3f | %8.2f %8.2f %8.2f | %+7.2f %+7.2f %+7.2f | %4.0f %4.0f | %s%s\n', labels{k}, r.times, r.uncapped, r.capped, r.stretch, ...
        r.uncapped - b.uncapped, r.capped - b.capped, r.stretch - b.stretch, r.bars, ks, repmat(' BOUND', 1, any(r.barsBound)));
end
end
