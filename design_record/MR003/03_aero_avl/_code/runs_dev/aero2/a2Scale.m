function c = a2Scale(c, kL, kD, dCoP)
%A2SCALE Shadow helper (aero rev B study, 19 Nov 2026): scale the aero maps of a car for sensitivity runs.
%   c = a2Scale(c, kL, kD, dCoP)   ClA * kL, CdA * kD, CoP + dCoP on every map in c.aero.maps (full / front / wings).
% The CoP column of a 'cop'-convention map already holds the drag pitching moment, so it is shifted, not rescaled.
f = fieldnames(c.aero.maps);
for i = 1:numel(f)
    m = c.aero.maps.(f{i});
    m.ClA = m.ClA * kL; m.CdA = m.CdA * kD; m.CoP = m.CoP + dCoP;
    if isfield(m, 'ClA_F') && ~isempty(m.ClA_F), m.ClA_F = m.ClA_F * kL + dCoP * m.ClA; end
    if isfield(m, 'ClA_R') && ~isempty(m.ClA_R), m.ClA_R = m.ClA - m.ClA_F; end
    c.aero.maps.(f{i}) = m;
end
end
