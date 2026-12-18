format compact
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0);
f = which('fsEventTimesQSS'); fprintf('%s\n', f); s = fileread(f); fprintf('%s\n', s(1:min(end, 6000)));
f = which('lap_sim'); fprintf('%s\n', f); s = splitlines(string(fileread(f))); fprintf('%s\n', s(1:min(end, 60)));
s = splitlines(string(fileread(which('lap_sim')))); k = find(contains(s, 'res.') & contains(s, '=')); for j = k(1:min(end, 60))', fprintf('%d: %s\n', j, strtrim(s(j))); end
Cc = load(fullfile(R0,'data','scoring','FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1}); fprintf('ctx %s version %s TminSource %s; tracks fields %s\n', fc{1}, ctx.version, ctx.TminSource, strjoin(fieldnames(ctx.tracks), ' '));
fprintf('autocross %d, endurance %d; slugs AX: %s\n', numel(ctx.tracks.autocross), numel(ctx.tracks.endurance), strjoin(string(ctx.tracks.slug.autocross), ' ')); 
t = ctx.tracks.autocross{1}; disp(fieldnames(t)');
