function c = msClear(Ms, I, ko, cb)
%MSCLEAR Mass study: clearance margins of a sized model (bfeR3Solve with keep-outs ko) and the 'not worse than baseline' test.
%   c.member, c.mg = min of engine / ie / rear margin per tube member (plates, engine, mounts excluded).
%   With cb (the baseline's c): c.ok = every member's margin >= min(0, its baseline margin) - 0.05 mm; c.bad lists offenders.
Rc = bfeR3Solve(Ms, I.S, ko); T = Rc.clear; T = T(~ismember(T.cls, {'plate', 'engine', 'mount'}), :);
c.member = T.member; c.mg = min([T.engineMargin_mm, T.ieMargin_mm, T.rearMargin_mm], [], 2);
c.minEng = min(T.engineMargin_mm); c.minIe = min(T.ieMargin_mm); c.minRear = min(T.rearMargin_mm); c.ok = true; c.bad = '';
q = c.mg < 0; s = ''; for j = find(q)', s = [s sprintf('%s(%s) %.1f; ', T.member{j}, T.tube{j}, c.mg(j))]; end, c.neg = s; %#ok<AGROW>
if nargin > 3 && ~isempty(cb)
    [tf, loc] = ismember(c.member, cb.member); base = zeros(size(c.mg)); base(tf) = cb.mg(loc(tf));
    b = c.mg < min(0, base) - 0.05; c.ok = ~any(b); s = '';
    for j = find(b)', s = [s sprintf('%s(%s) %.1f vs %.1f; ', T.member{j}, T.tube{j}, c.mg(j), base(j))]; end, c.bad = s; %#ok<AGROW>
end
end
