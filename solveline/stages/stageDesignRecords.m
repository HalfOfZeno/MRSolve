function out = stageDesignRecords(spec, in, rc)
%STAGEDESIGNRECORDS Import stage 'designRecords' (20 Nov 2026, 'import2' solveline): the design notes and lists of the
% workstreams that are not (yet) stage outputs - aero rev B, intake / exhaust rev H, cockpit, corners CAD parts, more
% parts, frame r6.3b tasks (tabs, engine mounts, light-weighting) - carried WORD FOR WORD into a run record for the Car
% page: per file its size, date and content hash, the title, every markdown table and numbered / bulleted item
% (slMdRead), and CSV files as tables. It never computes a number: what the page shows is what the files say.
%   def = stageDesignRecords()               stage definition
%   out = stageDesignRecords(spec, in, rc)   run it
% OPTIONS .records  n x 2 cell {topic, file} (absolute paths; default: the 20 Nov 2026 MR003 set below)
% OUTPUT out: .specId .specHash .records (struct array: topic file name kind bytes modified md5 title tables items)
if nargin == 0, out = definition(); return, end
R = in.records; n = size(R, 1);
rec = struct('topic', {}, 'file', {}, 'name', {}, 'kind', {}, 'bytes', {}, 'modified', {}, 'md5', {}, 'title', {}, 'tables', {}, 'items', {});
for k = 1:n
    rc.progress((k - 1) / n, sprintf('reading %s', R{k, 2}));
    f = R{k, 2}; [fd, nm, ex] = fileparts(f); d = dir(f); [~, man] = slHashFiles({f}, fd);
    T = struct('section', {}, 'sub', {}, 'columns', {}, 'rows', {}); I = struct('section', {}, 'group', {}, 'no', {}, 'title', {}, 'text', {}); ti = '';
    switch lower(ex)
        case '.md'
            D = slMdRead(f); ti = D.title;
            for j = 1:numel(D.tables), T(end + 1) = struct('section', D.tables(j).section, 'sub', D.tables(j).sub, 'columns', {D.tables(j).columns}, 'rows', {D.tables(j).rows}); end %#ok<AGROW>
            for j = 1:numel(D.items)
                it = D.items(j); I(end + 1) = struct('section', fieldOr(it, 'section', ''), 'group', fieldOr(it, 'group', ''), 'no', it.no, 'title', it.title, 'text', it.text); %#ok<AGROW>
            end
        case '.csv'
            Q = readtable(f, 'TextType', 'char', 'Delimiter', ',', 'VariableNamingRule', 'preserve');
            c = table2cell(Q); c(cellfun(@(v) isnumeric(v) || islogical(v), c)) = cellfun(@num, c(cellfun(@(v) isnumeric(v) || islogical(v), c)), 'UniformOutput', false);
            T = struct('section', 'whole file', 'sub', '', 'columns', {Q.Properties.VariableNames}, 'rows', {c});
            ti = sprintf('%s (%d rows x %d columns)', [nm ex], height(Q), width(Q));
        otherwise
            error('MRSolve:designRecords:kind', 'Record %s: only .md and .csv files are carried.', f);
    end
    rec(k) = struct('topic', R{k, 1}, 'file', strrep(f, '\', '/'), 'name', [nm ex], 'kind', ex(2:end), 'bytes', d.bytes, ...
        'modified', char(datetime(d.datenum, 'ConvertFrom', 'datenum', 'Format', 'yyyy-MM-dd HH:mm')), 'md5', man(1).md5, 'title', ti, 'tables', {T}, 'items', {I});
end
out = struct('specId', spec.id, 'specHash', spec.hash, 'records', {rec});
rc.progress(1, 'done');
end

function def = definition()
def = struct('name', 'designRecords', 'deps', {{'fn:slMdRead'}}, 'needs', {{}}, 'options', {{'records'}}, ...
    'inputs', @inputs, 'gate', @gate, 'summary', @summary);
end

function [in, key] = inputs(spec, up, sopts, rc) %#ok<INUSL>
if isfield(sopts, 'records'), R = sopts.records;
else
    V = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view'; M = fullfile(V, 'MR003_demo_records'); H = fullfile(rc.codeRoot, 'runs', '_dev', 'mhb');
    R = {'frame r6.3b: tabs, engine mounts, front actuation, light-weighting', fullfile(H, 'MR003_r6p3b_tasks_r0.md'); ...
         'frame r6.3b: light-weighting study', fullfile(H, 'MR003_r6p3b_light_study_r0.md'); ...
         'frame r6.3b: issued FE members (U static / buckling, max of pinned and rigid bosses)', fullfile(H, 'final', 'r6p3b_final_fe_members.csv'); ...
         'frame r6.3b: overstressed member ends (gusset rows)', fullfile(H, 'final', 'r6p3b_final_hot_ends.csv'); ...
         'tabs r6.3b', fullfile(rc.codeRoot, 'runs', '_dev', 'cadpack', 'tabs_r6p3b', 'tabs.md'); ...
         'aero rev B', fullfile(M, 'MR003_aero_revB_status.md'); ...
         'intake / exhaust rev H', fullfile(M, 'MR003_ie_revH_status.md'); ...
         'cockpit: footwell and template', fullfile(M, 'MR003_cockpit_template_r0.md'); ...
         'cockpit: footwell keep-out', fullfile(M, 'MR003_footwell_keepout.csv'); ...
         'cockpit: steering column route', fullfile(M, 'MR003_column_route_r0.csv'); ...
         'corners CAD', fullfile(M, 'MR003_corners_cad_r0.md'); ...
         'corners CAD parts list', fullfile(M, 'MR003_corners_parts_list.csv'); ...
         'more parts CAD (drivetrain, attenuator, intake / exhaust, aero)', fullfile(M, 'MR003_more_parts_cad_r0.md'); ...
         'more parts list', fullfile(M, 'MR003_more_parts_list_r0.csv')};
end
for k = 1:size(R, 1), if ~isfile(R{k, 2}), error('MRSolve:designRecords:file', 'Record file not found: %s', R{k, 2}); end, end
in = struct('records', {R});
key = struct('files', slHashFiles(R(:, 2)', rc.codeRoot), 'topics', {R(:, 1)'});
end

function g = gate(out)
r = out.records;
g = struct('pass', ~isempty(r), 'message', sprintf('%d design records imported word for word: %d tables, %d list items', numel(r), ...
    sum(arrayfun(@(x) numel(x.tables), r)), sum(arrayfun(@(x) numel(x.items), r))), 'metrics', struct('nRecords', numel(r)), 'warnings', {{}});
end

function s = summary(out)
s = struct('nRecords', numel(out.records), 'topics', {{out.records.topic}});
end

function s = num(v)
if islogical(v), s = mat2str(v); elseif isnan(v), s = ''; elseif abs(v - round(v)) < 1e-9 && abs(v) < 1e12, s = sprintf('%d', round(v)); else, s = sprintf('%.6g', v); end
end

function v = fieldOr(s, f, d), if isstruct(s) && isfield(s, f), v = s.(f); else, v = d; end, end
