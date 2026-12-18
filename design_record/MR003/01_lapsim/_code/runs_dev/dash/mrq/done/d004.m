Q = load(fullfile('runs', '_dev', 'frame2', 'r6_final_clear.mat'));
fn = fieldnames(Q); for k = 1:numel(fn), v = Q.(fn{k}); fprintf('%s: %s %s\n', fn{k}, class(v), mat2str(size(v))); if isstruct(v) && isscalar(v), disp(fieldnames(v)'); end, end
try
    R = Q.(fn{1}); if ~isfield(R, 'clear'), for k = 1:numel(fn), if isstruct(Q.(fn{k})) && isfield(Q.(fn{k}), 'clear'), R = Q.(fn{k}); end, end, end
    c = R.clear; disp(class(c)); disp(size(c));
    if istable(c), disp(c.Properties.VariableNames); disp(c(1:min(height(c), 60), :)); end
    if isstruct(c), disp(fieldnames(c)'); for f = fieldnames(c)', w = c.(f{1}); fprintf('clear.%s: %s %s\n', f{1}, class(w), mat2str(size(w))); if istable(w), disp(w.Properties.VariableNames); disp(w(1:min(height(w), 40), :)); elseif isnumeric(w) && numel(w) < 30, disp(w); elseif ischar(w), disp(w); end, end, end
    for f = {'rearMinMargin', 'engineMinMargin', 'ieMinMargin', 'filterName', 'filterMargin', 'filterMember'}
        if isfield(R, f{1}), w = R.(f{1}); fprintf('%s: ', f{1}); disp(w); end
    end
catch e, disp(getReport(e)); end
% the T 8.2 lines of designAero and the note file
s = splitlines(string(fileread(fullfile('aero', 'designAero.m')))); i = find(contains(s, 'T 8.2') | contains(s, 'T.7')); for k = i', fprintf('designAero:%d: %s\n', k, strtrim(s(k))); end
s = splitlines(string(fileread(fullfile('Claude outputs', 'FS aero ranges and novel concepts.md')))); i = find(contains(s, 'T 8.2')); for k = i', fprintf('FSaero.md:%d: %s\n', k, extractBefore(s(k) + " ", min(strlength(s(k)) + 1, 700))); end
s = splitlines(string(fileread(fullfile('rules', 'checkRules.m')))); i = find(contains(s, 'T 8') | contains(s, 'aero', 'IgnoreCase', true)); for k = i', fprintf('checkRules:%d: %s\n', k, extractBefore(s(k) + " ", min(strlength(s(k)) + 1, 400))); end
type(fullfile('chassis', 'ieEnvelopes.m'));
