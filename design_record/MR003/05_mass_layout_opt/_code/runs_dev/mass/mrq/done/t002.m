Q0 = load('runs\_dev\frame2\r6_inputs.mat'); LC = Q0.LC5; disp(class(LC)); disp(size(LC)); fn = fieldnames(LC); disp(fn');
for k = 1:numel(LC)
    s = sprintf('%2d ', k);
    for j = 1:numel(fn), v = LC(k).(fn{j});
        if ischar(v) || isstring(v), s = [s sprintf('%s=%s | ', fn{j}, char(v))]; elseif isnumeric(v) && numel(v) <= 4, s = [s sprintf('%s=%s | ', fn{j}, mat2str(round(v, 3)))]; elseif islogical(v) && isscalar(v), s = [s sprintf('%s=%d | ', fn{j}, v)]; end %#ok<AGROW>
    end
    if strlength(s) > 420, s = [s(1:420) ' ...']; end, fprintf('%s\n', s);
end
try, c = Q0.car5.structure; disp(c.loadFactors); disp(c.safetyFactor); disp(c.material); catch e, disp(e.message); end
L2 = load('runs\_dev\frame2\r6p2_final.mat'); Qq = L2.r62.o.Q; disp(Qq.cases'); disp(Qq.kind'); disp(Qq.allow); disp(Qq.info);
