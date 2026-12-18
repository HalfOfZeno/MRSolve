function V = viewDesignRecords(out)
%VIEWDESIGNRECORDS View payload of the import stage 'designRecords' (stageDesignRecords), schema 1 (20 Nov 2026), for
% the Car page: one row per record, its tables (CSV rows at most 400 per table) and its list items, word for word.
% Pure reshaping of out: no solver, scorer or file call (tests/app/test_viz_readonly.m).
V = struct('schema', 1, 'stage', 'designRecords', 'specId', char(out.specId));
r = out.records;
V.list = struct('topic', {r.topic}, 'file', {r.name}, 'kind', {r.kind}, 'title', {r.title}, 'modified', {r.modified}, ...
    'bytes', {r.bytes}, 'nTables', num2cell(arrayfun(@(x) numel(x.tables), r)), 'nItems', num2cell(arrayfun(@(x) numel(x.items), r)), 'md5', {r.md5});
rec = struct('topic', {}, 'file', {}, 'title', {}, 'tables', {}, 'items', {});
for k = 1:numel(r)
    T = r(k).tables;
    for j = 1:numel(T), if size(T(j).rows, 1) > 400, T(j).rows = T(j).rows(1:400, :); T(j).sub = sprintf('%s (first 400 rows)', T(j).sub); end, end
    rec(k) = struct('topic', r(k).topic, 'file', r(k).file, 'title', r(k).title, 'tables', {T}, 'items', {r(k).items});
end
V.records = rec;
end
