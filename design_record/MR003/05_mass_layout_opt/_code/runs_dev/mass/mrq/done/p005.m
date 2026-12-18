Q = r61.o.Q; R = Q.R; X = Q.X; E = Q.E; lab = Q.lab; nC = numel(Q.cases); isD = strcmp(Q.kind, 'design');
el = {'M8_-EA','ME_-EA','M8-EB','ME-EB','DHa-EC','DLa-ELa','DHa-ELa','DLa-DHa','DHb-ED','DLb-ELb','DHb-ELb','DLb-DHb','PB-DLa','DLa-DLb','DLb-PB_','PM-DHa','DHa-DHb','DHb-PM_'};
G = struct(); fprintf('cases: '); fprintf('%d=%s | ', [num2cell(1:nC); cellfun(@(s) s(1:min(end, 28)), Q.cases, 'uni', 0)]); fprintf('\n');
for k = 1:numel(el)
    e = find(strcmp(lab, el{k})); if numel(e) ~= 1, fprintf('%s: %d elements\n', el{k}, numel(e)); if isempty(e), continue, end, end
    for q = 1:numel(e)
        a = X(E(e(q), 1), :); b = X(E(e(q), 2), :); Lm = norm(b - a); ex = (b - a) / Lm; ref = [0 0 1]; if abs(ex * ref') > 0.9, ref = [0 1 0]; end
        ey = cross(ref, ex); ey = ey / norm(ey); ez = cross(ex, ey); lam = [ex; ey; ez];
        fl = squeeze(R.elForce(e(q), :, :));   % 12 x cases
        g.a = a; g.b = b; g.L = Lm; g.N = fl(7, :); g.F1 = (lam' * fl(1:3, :))'; g.M1 = (lam' * fl(4:6, :))'; g.F2 = (lam' * fl(7:9, :))'; g.M2 = (lam' * fl(10:12, :))'; g.fl = fl;
        nm = matlab.lang.makeValidName(strrep(el{k}, '-', '__')); if q > 1, nm = sprintf('%s_%d', nm, q); end; G.(nm) = g;
        fprintf('%-8s L %5.1f  a %s b %s D %.2f t %.3f\n', el{k}, Lm, mat2str(round(a, 1)), mat2str(round(b, 1)), R.D(e(q)), R.t(e(q)));
        fprintf('   N    '); fprintf('%6.0f ', g.N); fprintf('\n   V    '); fprintf('%6.0f ', hypot(fl(8, :), fl(9, :)));
        fprintf('\n   Mb1  '); fprintf('%6.1f ', hypot(fl(5, :), fl(6, :)) / 1e3); fprintf('\n   Mb2  '); fprintf('%6.1f ', hypot(fl(11, :), fl(12, :)) / 1e3);
        fprintf('\n   T    '); fprintf('%6.1f ', fl(10, :) / 1e3); fprintf('\n');
    end
end
% nodal resultants from the mount members on the engine bosses and on the frame nodes (force the member applies to the node = - element end force)
nd = {'EA', {'M8___EA', 2; 'ME___EA', 2}; 'EB', {'M8__EB', 2; 'ME__EB', 2}; 'EC', {'DHa__EC', 2}; 'ELa', {'DLa__ELa', 2; 'DHa__ELa', 2}; 'ED', {'DHb__ED', 2}; 'ELb', {'DLb__ELb', 2; 'DHb__ELb', 2}; ...
      'DHa', {'DHa__EC', 1; 'DHa__ELa', 1; 'DLa__DHa', 2}; 'DLa', {'DLa__ELa', 1; 'DLa__DHa', 1}; 'DHb', {'DHb__ED', 1; 'DHb__ELb', 1; 'DLb__DHb', 2}; 'DLb', {'DLb__ELb', 1; 'DLb__DHb', 1}};
disp(fieldnames(G)');
for k = 1:size(nd, 1)
    F = zeros(nC, 3); M = zeros(nC, 3); c = nd{k, 2};
    for q = 1:size(c, 1), g = G.(c{q, 1}); F = F + g.(sprintf('F%d', c{q, 2})); M = M + g.(sprintf('M%d', c{q, 2})); end
    NF.(nd{k, 1}) = F; NM.(nd{k, 1}) = M;
    fprintf('%s  Fx: ', nd{k, 1}); fprintf('%6.0f ', F(:, 1)); fprintf('\n     Fy: '); fprintf('%6.0f ', F(:, 2)); fprintf('\n     Fz: '); fprintf('%6.0f ', F(:, 3));
    fprintf('\n     Mx: '); fprintf('%6.1f ', M(:, 1) / 1e3); fprintf('\n     My: '); fprintf('%6.1f ', M(:, 2) / 1e3); fprintf('\n     Mz: '); fprintf('%6.1f ', M(:, 3) / 1e3); fprintf('\n');
end
cases = Q.cases; kind = Q.kind; save('runs\_dev\cadpack\engine_diff\ed_loads.mat', 'G', 'NF', 'NM', 'cases', 'kind');
% chain: exact centre distance for integer links
p = 15.875; z1 = 13; z2 = 52; r1 = p / (2 * sind(180 / z1)); r2 = p / (2 * sind(180 / z2));
Lc = @(C) 2 * sqrt(C.^2 - (r2 - r1).^2) + r1 * (pi - 2 * asin((r2 - r1) ./ C)) + r2 * (pi + 2 * asin((r2 - r1) ./ C));
C0 = norm([1626.2 - 1458.0, 251.8 - 358.0]); fprintf('C0 %.2f links %.3f r1 %.2f r2 %.2f\n', C0, Lc(C0) / p, r1, r2);
for n = [58 60 62], C = fzero(@(C) Lc(C) / p - n, C0); fprintf('links %d: C = %.2f (dC %.2f); +1%% wear C = %.2f\n', n, C, C - C0, fzero(@(C) Lc(C) / p - n * 1.01, C0)); end
% diff housing extents (1 mm bins)
P = ko5.rearKO(1).P; r = hypot(P(:,1) - 1626.2, P(:,3) - 251.8);
for yy = [55:1:106, -150:1:-108], m = P(:,2) >= yy & P(:,2) < yy + 1; if any(m), fprintf('[%d %.1f %d] ', yy, max(r(m)), nnz(m)); end, end; fprintf('\n');
fprintf('diff cloud centre check: X %.2f Z %.2f\n', mean(P(r > 39 & r < 41, 1)), mean(P(r > 39 & r < 41, 3)));
disp(Q.info.chain_N); disp(r61.I.S.engine.box); disp(car5.mass.components(find(contains({car5.mass.components.name}, 'Engine'), 1)));
