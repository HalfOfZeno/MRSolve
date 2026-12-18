% e024: lap traces, part 2 - check accel / skidpad times, write autocross / endurance course traces (with track x / y where the track has them), RB score line
T4 = struct(); T4.D = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\dash2\lap'; T4.O = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_lap';
Z = load(fullfile(T4.D, 'MR003A_traces.mat')); L = Z.L; ev = Z.ev; SR = Z.LT.SR; cR = Z.cR;
fprintf('RB score: capped %s | uncapped %s | stretch %s\n', jsonencode(SR.pointsCapped), jsonencode(SR.pointsUncapped), jsonencode(SR.stretch));
fprintf('accel lap_time %.4f vs timesRaw %.4f; skidpad %.4f vs %.4f\n', ev.accel.lap_time, SR.timesRaw.accel_s, ev.skidpad.lap_time, SR.timesRaw.skidpad_s);
ft = tracks_fsae(cR.sim.mesh_m, L.veh); fprintf('ft.accel fields: %s\nft.skidpad fields: %s\n', strjoin(fieldnames(ft.accel)', ' '), strjoin(fieldnames(ft.skidpad)', ' '));
for nm = {'autocross', 'endurance'}
    A = L.(nm{1}); fprintf('%s: class %s size %s\n', nm{1}, class(A), mat2str(size(A))); if isstruct(A), fprintf('  fields: %s\n', strjoin(fieldnames(A)', ' ')); end
    if iscell(A), A = [A{:}]; end
    if isstruct(A) && isfield(A, 'courses'), A = A.courses; if iscell(A), A = [A{:}]; end, fprintf('  courses: %d, fields %s\n', numel(A), strjoin(fieldnames(A)', ' ')); end
    for k = 1:numel(A)
        r = A(k); f = fieldnames(r); n = cellfun(@(x) numel(r.(x)) * (isnumeric(r.(x)) && isvector(r.(x))), f); if ~any(n > 10), sub = f(cellfun(@(x) isstruct(r.(x)), f)); fprintf('  course %d: no vectors; sub-structs %s\n', k, strjoin(sub', ' ')); if ~isempty(sub), r = r.(sub{1}); f = fieldnames(r); n = cellfun(@(x) numel(r.(x)) * (isnumeric(r.(x)) && isvector(r.(x))), f); end, end
        if ~any(n > 10), continue, end
        N = mode(n(n > 10)); keep = f(n == N); T = table(); for j = 1:numel(keep), T.(keep{j}) = r.(keep{j})(:); end
        fc = fullfile(T4.D, sprintf('MR003A_RB_%s_%02d_trace.csv', nm{1}, k)); writetable(T, fc); copyfile(fc, T4.O); if k == 1, fprintf('  %s: %d rows, columns %s\n', nm{1}, N, strjoin(keep', ' ')); end
    end
end
for nm = {'accel', 'skidpad'}, tr = ft.(nm{1}); f = fieldnames(tr); xy = f(ismember(lower(f), {'x', 'y', 'xy', 'x_m', 'y_m'})); fprintf('%s track xy fields: %s\n', nm{1}, strjoin(xy', ' ')); end
d = dir(fullfile(T4.O, '*.csv')); fprintf('OneDrive MR003_lap: %d CSVs\n', numel(d));
