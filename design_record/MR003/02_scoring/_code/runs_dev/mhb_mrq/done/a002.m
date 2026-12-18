RD = fullfile(MH, 'rules'); if ~isfolder(RD), mkdir(RD); end
pt = 'E:\MiKTeX\miktex\bin\x64\pdftotext.exe';
src = {'C:\Users\yoges\Downloads\FS-Rules_2026_v1.1.pdf', 'FS-Rules_2026_v1.1.txt'; 'C:\Users\yoges\Downloads\FSAE_Rules_2027_V1.pdf', 'FSAE_Rules_2027_V1.txt'};
for k = 1:2, [st, ou] = system(sprintf('"%s" -layout "%s" "%s"', pt, src{k, 1}, fullfile(RD, src{k, 2}))); d = dir(fullfile(RD, src{k, 2})); fprintf('%d %s %d bytes %s\n', st, src{k, 2}, d.bytes, ou); end
% grep the repo for rule cites on bolted joints / fasteners
fl = [dir(fullfile(R0, '**', '*.m')); dir(fullfile(R0, '**', '*.md'))]; pat = {'T 3.16', 'T3.16', 'T 10.1', 'T 10.2', 'T10.1', 'T10.2', 'T 3.11.5', 'T 3.11.6'}; nh = 0;
for k = 1:numel(fl)
    fn = fullfile(fl(k).folder, fl(k).name); if contains(fn, '.git') || contains(fn, [filesep 'mhb' filesep]) || fl(k).bytes > 3e6, continue, end
    try, L = readlines(fn); catch, continue, end
    q = find(contains(L, pat));
    for j = q(1:min(end, 4))', s = strtrim(L(j)); if strlength(s) > 400, i0 = min(cellfun(@(p) min([strfind(char(s), p) inf]), pat)); i0 = max(1, i0 - 150); s = extractBetween(s, i0, min(strlength(s), i0 + 400)); end
        fprintf('%s:%d: %s\n', erase(fn, R0), j, s); nh = nh + 1; end
    if nh > 120, break, end
end
