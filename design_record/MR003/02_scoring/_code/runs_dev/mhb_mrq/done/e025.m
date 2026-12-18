% e025: add track x / y (tracks_fsae, interpolated on s) to the accel and skidpad trace CSVs
T5 = struct(); T5.D = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\dash2\lap'; T5.O = 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_lap';
Z = load(fullfile(T5.D, 'MR003A_traces.mat')); ft = tracks_fsae(Z.cR.sim.mesh_m, Z.L.veh);
for nm = {'accel', 'skidpad'}
    f = fullfile(T5.D, sprintf('MR003A_RB_%s_trace.csv', nm{1})); T = readtable(f); tr = ft.(nm{1}); s = mod(T.s, tr.length); T.x = interp1(tr.s(:), tr.x(:), s, 'linear', 'extrap'); T.y = interp1(tr.s(:), tr.y(:), s, 'linear', 'extrap');
    writetable(T, f); copyfile(f, T5.O); fprintf('%s: x / y added (%d rows)\n', nm{1}, height(T));
end
