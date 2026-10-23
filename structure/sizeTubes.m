function T = sizeTubes(members, st)
%SIZETUBES Pick the lightest catalogue tube for every two-force member
% from its worst tension and compression over the load cases (14 Oct 2026):
% yield (sigma = P / A <= yield / SF) and Euler buckling in compression
% (P <= pi^2 E I / (K L)^2 / SF, K from car.structure.bucklingK, 1 =
% pinned-pinned rod ends). Reports the actual factors of safety of the
% chosen tube and the governing case.
%
%   T = sizeTubes(members, st)
%     members: struct array with .name, .length_mm, .tension_N (max, >= 0),
%              .compression_N (max magnitude, >= 0), .tensionCase,
%              .compressionCase
%     st:      car.structure (structureDefaults)
%   T: table member | length | tension | compression | governing | OD | wall
%      | mass per metre | FoS yield | FoS buckling | ok
mat = st.material; cat = st.catalogue; SF = st.safetyFactor; K = st.bucklingK;
E = mat.E_MPa; sy = mat.yield_MPa;
A = pi / 4 * (cat(:, 1).^2 - (cat(:, 1) - 2 * cat(:, 2)).^2);                     % mm^2
I = pi / 64 * (cat(:, 1).^4 - (cat(:, 1) - 2 * cat(:, 2)).^4);                    % mm^4
mpl = A * 1e-6 * mat.density_kgm3;                                                  % kg/m
n = numel(members);
rows = cell(n, 11);
for k = 1:n
    m = members(k); L = m.length_mm;
    Pt = max(m.tension_N, 0); Pc = max(m.compression_N, 0);
    fosY = sy * A / max(max(Pt, Pc), 1e-9);
    Pcr = pi^2 * E * I / (K * L)^2;
    fosB = Pcr / max(Pc, 1e-9);
    okTube = fosY >= SF & fosB >= SF;
    cand = find(okTube);
    if isempty(cand), [~, j] = max(min(fosY, fosB)); ok = false; else, [~, q] = min(mpl(cand)); j = cand(q); ok = true; end
    if fosB(j) < fosY(j), gov = ['buckling: ' m.compressionCase]; else, gov = ['yield: ' m.tensionCase]; if Pc > Pt, gov = ['yield: ' m.compressionCase]; end, end
    rows(k, :) = {m.name, L, Pt, Pc, gov, cat(j, 1), cat(j, 2), mpl(j), fosY(j), fosB(j), ok};
end
T = cell2table(rows, 'VariableNames', {'Member', 'Length_mm', 'Tension_N', 'Compression_N', 'Governing', 'OD_mm', 'Wall_mm', 'kg_per_m', 'FoS_yield', 'FoS_buckling', 'ok'});
end
