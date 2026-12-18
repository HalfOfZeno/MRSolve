% b004: nested hardpoints
for ax_ = {'hpFront', 'hpRear'}
    h = car0.geometry.(ax_{1}); fprintf('%s side %s corner %s\n', ax_{1}, h.side, h.corner);
    for f_ = {'upper', 'lower', 'tie', 'wheel', 'pushrod', 'bellcrank', 'damper'}
        s = h.(f_{1}); fn = fieldnames(s);
        for k = 1:numel(fn), v = s.(fn{k}); if isnumeric(v) && numel(v) <= 12, fprintf('  %s.%s = %s\n', f_{1}, fn{k}, mat2str(v, 6)); else, fprintf('  %s.%s (%s %s)\n', f_{1}, fn{k}, class(v), mat2str(size(v))); end, end
    end
end
