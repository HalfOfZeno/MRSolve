% grep helper: find wing geometry / rule sources on disk
pats = {'aeroO', 'T 8\.2', '1490\.9', '-346', 'xFWlow', 'swan', 'CV 1\.3', 'T 1\.1\.18', 'surfaceEnvelope\('};
roots = {pwd, 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view'};
ext = {'*.m', '*.md', '*.txt', '*.csv', '*.json'};
for r = 1:numel(roots)
    F = {};
    for e = 1:numel(ext), d = dir(fullfile(roots{r}, '**', ext{e})); d = d([d.bytes] < 3e6); F = [F; fullfile({d.folder}', {d.name}')]; end %#ok<AGROW>
    F = F(~contains(F, [filesep '.git' filesep]) & ~contains(F, [filesep 'archive' filesep]) & ~contains(F, 'aero_map_MR003_revA_') & ~contains(F, [filesep 'dash' filesep]) & ~contains(F, [filesep '_cache' filesep]));
    fprintf('root %s: %d files\n', roots{r}, numel(F));
    for k = 1:numel(F)
        try, s = fileread(F{k}); catch, continue, end
        for p = 1:numel(pats)
            [tok, st] = regexp(s, pats{p}, 'match', 'start');
            if isempty(st), continue, end
            fprintf('%-18s x%-3d %s\n', pats{p}, numel(st), strrep(F{k}, [pwd filesep], ''));
        end
    end
end
