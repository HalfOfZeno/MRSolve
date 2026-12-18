L = load(fullfile('runs', '_dev', 'frame2', 'r6_inputs.mat'));
a = L.aeroO; disp(a);
for f = fieldnames(a)', v = a.(f{1}); if isstruct(v), fprintf('--- aeroO.%s\n', f{1}); disp(v); fn = fieldnames(v); for j = 1:numel(fn), w = v.(fn{j}); if isnumeric(w) && numel(w) <= 40, fprintf('  %s = %s\n', fn{j}, mat2str(w, 6)); elseif ischar(w), fprintf('  %s = %s\n', fn{j}, w); elseif isstruct(w), fprintf('  %s struct: %s\n', fn{j}, strjoin(fieldnames(w)', ',')); disp(w); end, end, end, end
fprintf('--- I5 fields\n'); disp(fieldnames(L.I5)');
S = L.I5.S; disp(S); 
try, fprintf('mh: '); disp(S.mh); fprintf('post: '); disp(S.post); catch e, disp(e.message); end
fprintf('--- I5.src\n'); disp(L.I5.src);
fprintf('--- rearKO\n'); r = L.ko5.rearKO; disp(class(r)); disp(size(r)); if isstruct(r), disp(r); end
T = load(fullfile('runs', '_dev', 'aero_revA', 'score_revA.mat')); disp(T.T);
G = load(fullfile('runs', '_dev', 'frame2', 'ie_revG_plenum.mat')); disp(G.ur); disp(G.vr); disp(size(G.P0));
% plenum box extents along principal axes
P = G.PG; c = mean(P); [~, ~, Vv] = svd(P - c, 'econ'); q = (P - c) * Vv; fprintf('plenum PCA extents %s\n', mat2str(max(q) - min(q), 5));
try, [~, vol] = convhull(P); fprintf('plenum hull volume %.3f L\n', vol / 1e6); catch e, disp(e.message); end
% car5 aero
ca = L.car5.aero; disp(ca); if isfield(ca, 'maps'), disp(ca.maps); end
mc = L.car5.mass.components; for k = 1:numel(mc), if contains(lower(mc(k).name), {'wing', 'undertray', 'intake', 'exhaust', 'plenum', 'muffler', 'airbox'}), fprintf('%s\n', jsonencode(mc(k))); end, end
d = dir(fullfile('runs', '_dev', 'dash', '_ref', 'aero_zip')); n = {d.name}; disp(n(~endsWith(n, '.csv')));
