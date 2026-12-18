Q = load('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mass\mass_results.mat'); disp(fieldnames(Q)');
C = Q.CANDN; disp(class(C)); disp(size(C));
if isstruct(C), disp(fieldnames(C)'); for k = 1:numel(C), f = fieldnames(C); s = ''; for j = 1:numel(f), v = C(k).(f{j}); if ischar(v) || isstring(v), s = [s sprintf('%s=%s | ', f{j}, char(v))]; elseif isnumeric(v) && isscalar(v), s = [s sprintf('%s=%.4g | ', f{j}, v)]; else, s = [s sprintf('%s<%s %s> | ', f{j}, class(v), mat2str(size(v)))]; end, end, fprintf('%d: %s\n', k, s); end, end
if iscell(C), for k = 1:numel(C), disp(class(C{k})); if isstruct(C{k}), disp(fieldnames(C{k})'); end, end, end
