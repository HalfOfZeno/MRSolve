disp(version); disp(pwd);
fprintf('ShowFigureWindows=%d desktop=%d\n', feature('ShowFigureWindows'), usejava('desktop'));
dashRoot = fullfile(pwd, 'runs', '_dev', 'dash');
z = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\aero_map_MR003_revA.zip';
ex = fullfile(dashRoot, '_ref', 'aero_zip');
if ~isfolder(ex), mkdir(ex); end
try
    f = unzip(z, ex); fprintf('%s\n', f{1:min(end, 12)}); fprintf('n files %d\n', numel(f));
    d = dir(fullfile(ex, '**', '*.md')); for k = 1:numel(d), fprintf('MD %s %d\n', fullfile(d(k).folder, d(k).name), d(k).bytes); end
    d = dir(fullfile(ex, '**', '*.txt')); for k = 1:numel(d), fprintf('TXT %s %d\n', fullfile(d(k).folder, d(k).name), d(k).bytes); end
catch e, disp(e.message); end
L = load(fullfile('runs', '_dev', 'frame2', 'r6_inputs.mat'));
disp(fieldnames(L)');
ko5 = L.ko5; disp(fieldnames(ko5)');
ie = ko5.ie; disp(fieldnames(ie)');
for k = 1:numel(ie)
    fprintf('%2d | %-48s | %-7s | P %s | r %g | clr %g | %s | %s | heat %g fuel %g\n', k, ie(k).name, ie(k).kind, mat2str(size(ie(k).P)), ie(k).r, ie(k).clr, ie(k).rides, ie(k).status, ie(k).clrHeat, ie(k).clrFuel);
end
disp(size(ko5.cloud)); disp(min(ko5.cloud)); disp(max(ko5.cloud));
G = load(fullfile('runs', '_dev', 'frame2', 'ie_revG_plenum.mat')); disp(fieldnames(G)'); disp(size(G.PG)); disp(min(G.PG)); disp(max(G.PG));
S = load(fullfile('runs', '_dev', 'aero_revA', 'score_revA.mat')); disp(fieldnames(S)');
fn = fieldnames(S); for k = 1:numel(fn), v = S.(fn{k}); fprintf('%s: %s %s\n', fn{k}, class(v), mat2str(size(v))); if isstruct(v), disp(fieldnames(v)'); end, end
fn = fieldnames(L); for k = 1:numel(fn), v = L.(fn{k}); fprintf('%s: %s %s\n', fn{k}, class(v), mat2str(size(v))); if isstruct(v), disp(fieldnames(v)'); end, end
