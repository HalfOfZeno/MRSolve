function D = slMdRead(file)
%SLMDREAD Read the tables and list items of a markdown note into plain structs (20 Nov 2026). A reader only: the
% import stages use it to carry the tables of a design note (tabs.md, engine_diff_mounts.md, the CAD package index)
% into a run record word for word, so the dashboard shows the note's own numbers and never retypes them.
%
%   D = slMdRead(file)
%   D.title     first level-1 heading
%   D.sections  cellstr of the level-1 / level-2 headings, in order
%   D.tables    struct array .section .sub (level-3 heading or '') .columns (1 x n cellstr) .rows (m x n cellstr)
%   D.items     struct array .section .group (the bold-only line above the list, or '') .no (list number; NaN for a
%               bullet) .title (the bold lead of the item, or '') .text (the rest, continuation lines joined)
% Markdown bold marks and back-ticks are stripped from cells and items; nothing else is changed.
if ~isfile(file), error('MRSolve:md:file', 'Markdown file not found: %s', file); end
tx = cellstr(readlines(file, 'Encoding', 'UTF-8'));
T = struct('section', {}, 'sub', {}, 'columns', {}, 'rows', {});
I = struct('section', {}, 'group', {}, 'no', {}, 'title', {}, 'text', {});
D = struct('title', '', 'sections', {{}}, 'tables', T, 'items', I);
sec = ''; sub = ''; grp = ''; i = 1; n = numel(tx);
isItem = @(s) ~isempty(regexp(s, '^(\d+\.|[-*])\s+', 'once'));
isBoldLine = @(s) ~isempty(regexp(s, '^\*\*[^*]+\*\*$', 'once'));
while i <= n
    s = strtrim(tx{i});
    if isempty(s), i = i + 1; continue, end
    if s(1) == '#'
        lvl = find(s ~= '#', 1) - 1; h = clean(s(lvl + 1:end));
        if lvl == 1 && isempty(D.title), D.title = h; end
        if lvl <= 2, sec = h; sub = ''; D.sections{end + 1} = h; else, sub = h; end
        grp = ''; i = i + 1; continue
    end
    if s(1) == '|' && i < n && ~isempty(regexp(strtrim(tx{i + 1}), '^\|[\s:\-|]+$', 'once'))
        cols = cellsOf(s); j = i + 2; R = cell(0, numel(cols));
        while j <= n && startsWith(strtrim(tx{j}), '|')
            c = cellsOf(strtrim(tx{j})); c(end + 1:numel(cols)) = {''}; R(end + 1, :) = c(1:numel(cols)); j = j + 1; %#ok<AGROW>
        end
        T(end + 1) = struct('section', sec, 'sub', sub, 'columns', {cols}, 'rows', {R}); %#ok<AGROW>
        i = j; continue
    end
    if isBoldLine(s), grp = clean(s); i = i + 1; continue, end
    if isItem(s)
        tk = regexp(s, '^(\d+)\.\s+(.*)$', 'tokens', 'once');
        if ~isempty(tk), no = str2double(tk{1}); body = tk{2};
        else, tk = regexp(s, '^[-*]\s+(.*)$', 'tokens', 'once'); no = NaN; body = tk{1}; end
        j = i + 1;
        while j <= n
            ts = strtrim(tx{j});
            if isempty(ts) || ts(1) == '#' || ts(1) == '|' || isItem(ts) || isBoldLine(ts), break, end
            body = [body ' ' ts]; j = j + 1; %#ok<AGROW>
        end
        ttl = ''; tt = regexp(body, '^\*\*(.+?)\*\*\s*(.*)$', 'tokens', 'once');
        if ~isempty(tt), ttl = tt{1}; body = tt{2}; end
        I(end + 1) = struct('section', sec, 'group', grp, 'no', no, 'title', clean(ttl), 'text', clean(body)); %#ok<AGROW>
        i = j; continue
    end
    i = i + 1;
end
D.tables = T; D.items = I;
end

function c = cellsOf(s)
s = regexprep(s, '^\|', ''); s = regexprep(s, '\|\s*$', '');
c = strsplit(s, '|', 'CollapseDelimiters', false);
for k = 1:numel(c), c{k} = clean(c{k}); end
end

function s = clean(s)
s = strtrim(strrep(strrep(s, '**', ''), '`', ''));
end
