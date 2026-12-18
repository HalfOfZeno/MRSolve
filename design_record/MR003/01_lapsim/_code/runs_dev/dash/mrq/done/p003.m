format compact
C = fullfile(R0,'runs','_dev','cadpack');
fl = {fullfile(C,'tabs_r6p2','tab_design.mat'), fullfile(C,'tabs_r6p2','tab_geom.mat'), fullfile(C,'tabs_r6p2','tab_loads.mat'), fullfile(C,'tabs_r6p2','export_opts.mat'), ...
    fullfile(C,'engine_diff','ed_design.mat'), fullfile(C,'engine_diff','ed_loads.mat'), fullfile(C,'engine_diff','diff_step_circles.mat'), ...
    fullfile(C,'actuation','hp_F04G_R05B.mat'), fullfile(C,'actuation','verify.mat'), fullfile(C,'actuation','probe_damper_host_span.mat'), ...
    fullfile(R0,'runs','_dev','turbo','turbo_curves.mat'), fullfile(R0,'runs','_dev','turbo','turbo_scores.mat'), fullfile(R0,'runs','_dev','turbo','turbo_scores2.mat'), ...
    fullfile(C,'ie_aero','ie_revG.mat'), fullfile(R0,'runs','_dev','frame2','r6_final_clear.mat')};
for i = 1:numel(fl)
    fprintf('\n=== %s\n', fl{i}); w = whos('-file', fl{i});
    for k = 1:numel(w), fprintf('   %-14s %-8s %s %d B\n', w(k).name, w(k).class, mat2str(w(k).size), w(k).bytes); end
    L = load(fl{i});
    f = fieldnames(L);
    for k = 1:numel(f)
        v = L.(f{k});
        if isstruct(v) && isscalar(v), fprintf('  -- %s:\n', f{k}); disp(v);
        elseif isstruct(v), fprintf('  -- %s (struct array %s) fields: %s\n', f{k}, mat2str(size(v)), strjoin(fieldnames(v)', ', ')); disp(v(1));
        elseif istable(v), fprintf('  -- %s table %s: %s\n', f{k}, mat2str(size(v)), strjoin(v.Properties.VariableNames, ', ')); disp(head(v, 4));
        end
    end
end
disp(fileread(fullfile(R0,'runs','_dev','turbo','turbo_scores2.txt')));
disp(fileread(fullfile(R0,'runs','_dev','turbo','turbo_scores.txt')));
