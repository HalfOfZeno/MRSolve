% e007 (task 4 prep): LC5 structure, factor / buckling lines in bfeStrength, where the ggv lives
S7 = struct(); S7.I6 = load('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\frame2\r6_inputs.mat'); LC5 = S7.I6.LC5; fprintf('LC5 class %s size %s\n', class(LC5), mat2str(size(LC5)));
if isstruct(LC5), disp(fieldnames(LC5)'); for k = 1:numel(LC5), fprintf('%d: %s\n', k, jsonencode(LC5(k))); end, elseif istable(LC5), disp(LC5); end
fprintf('aeroO: %s\n', jsonencode(S7.I6.aeroO)); fprintf('r6_inputs vars: %s\n', strjoin(fieldnames(S7.I6)', ' '));
t = splitlines(string(fileread(which('bfeStrength')))); h = find(contains(t, {'SFb', 'Kb', 'sfk', 'factor', '1.15', '1.5', 'kind', 'allow'})); for j = h(:)', fprintf('bfeStrength:%d: %s\n', j, strtrim(t(j))); end
t = splitlines(string(fileread(which('r6Size2')))); h = find(contains(t, {'SFb', 'butil', 'buck'})); for j = h(:)', fprintf('r6Size2:%d: %s\n', j, extractBefore(strtrim(t(j)) + " ", min(strlength(strtrim(t(j))) + 1, 240))); end
S7.car = getfield(getfield(load('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\frame2\r6p2_final.mat'), 'r62'), 'car'); fprintf('car fields: %s\n', strjoin(fieldnames(S7.car)', ' '));
w = which('loadCases'); fprintf('loadCases: %s\n', w); if ~isempty(w), t = splitlines(string(fileread(w))); fprintf('%s\n', strjoin(t(1:min(60, end)), newline)); end
