%DEV_TRACK_STATS_VS_REAL Generated vs real course statistics, on this
% machine (8 Nov 2026): the MATLAB check of the FS 2027 recalibration of
% track/generateRuleTrack.m that was fitted in Python (tools/tracks/
% compare_gen.py). Both pools are measured with the SAME MATLAB code
% (track/trackFeatureStats.m + trackSpeedProxy.m, the ports of
% tools/tracks/trackstats.py), so the comparison is self-consistent.
%
%   run('tools/tracks/dev_track_stats_vs_real.m')                (after setup)
%   runInBackground('tools/tracks/dev_track_stats_vs_real.m')    (second MATLAB)
% Optional, set before running:
%   libRoot  = the track library's data/tracks folder (default <repo>/data/tracks)
%   nPerSeed = courses per seed base (default 60); seedBases (default [1000 5000 9000])
%   withLegacy = true to add the FSAE-legacy generator as the 'before' column
% Output: the table in the Command Window and tests/results/track_stats_vs_real.csv
% Pass criterion (VERIFY.md): every generated MEDIAN inside the real p10-p90,
% and zero FS 2027 rule failures.
here = fileparts(mfilename('fullpath')); repo = fileparts(fileparts(here));
if ~exist('libRoot', 'var') || isempty(libRoot), libRoot = fullfile(repo, 'data', 'tracks'); end
if ~exist('nPerSeed', 'var') || isempty(nPerSeed), nPerSeed = 60; end
if ~exist('seedBases', 'var') || isempty(seedBases), seedBases = [1000 5000 9000]; end
if ~exist('withLegacy', 'var') || isempty(withLegacy), withLegacy = false; end
metrics = {'length_m', 'pct_straight', 'corners_per_km', 'hairpin_share', 'hairpins_per_km', 'R_p10_m', 'R_p50_m', 'R_p90_m', ...
    'longest_straight_m', 'straight_p50_m', 'n_slaloms', 'vavg_proxyB_mps', 'turn_abs_p50_deg', 'turn_abs_p90_deg', ...
    'total_abs_turn_deg_per_km', 'n_straights_ge10m'};
pq = @(x, q) localPctl(x, q);
out = {};
for ev = {'autocross', 'endurance'}
    isAX = strcmp(ev{1}, 'autocross');
    % ---- real pool: tier A/B centreline courses (autocross = the autocross
    % courses + FSG 2023 run open from a standing start, no staging piece)
    [~, ~, I] = real_track_set(libRoot, ev{1}, {'A', 'B'});
    I = I(I.variant == "centreline", :);
    realSt = cell(1, height(I));
    for k = 1:height(I)
        t = load_real_track(char(fullfile(libRoot, I.csv(k))), struct('asAutocross', isAX, 'staging_m', 0));   % char: see NOTES.md (string path)
        realSt{k} = trackFeatureStats(t);
    end
    % ---- generated pool (FS2027 default) and optional legacy
    pools = {'FS2027'}; if withLegacy, pools{end+1} = 'FSAE-legacy'; end
    genSt = struct(); nFail = struct();
    for p = 1:numel(pools)
        key = strrep(pools{p}, '-', '_'); g = {}; nf = 0;
        for s0 = seedBases
            for k = 0:nPerSeed - 1
                t = generateRuleTrack(ev{1}, struct('seed', s0 + k, 'ruleset', pools{p}));
                g{end+1} = trackFeatureStats(t); %#ok<SAGROW>
                if strcmp(pools{p}, 'FS2027') && ~t.rules.allPass, nf = nf + 1; end
            end
        end
        genSt.(key) = g; nFail.(key) = nf;
    end
    fprintf('\n=== %s: real %d courses (%s); generated %d per pool; FS 2027 rule failures %d\n', ev{1}, height(I), ...
        strjoin(cellstr(I.slug)', ', '), numel(genSt.FS2027), nFail.FS2027);
    fprintf('%-26s %26s %26s %s\n', 'metric', 'real p10 / p50 / p90', 'FS2027 p10 / p50 / p90', 'inside');
    for m = 1:numel(metrics)
        r = cellfun(@(s) s.(metrics{m}), realSt); gv = cellfun(@(s) s.(metrics{m}), genSt.FS2027);
        R3 = [pq(r, 10), pq(r, 50), pq(r, 90)]; G3 = [pq(gv, 10), pq(gv, 50), pq(gv, 90)];
        inside = G3(2) >= R3(1) - 1e-9 && G3(2) <= R3(3) + 1e-9;
        line = sprintf('%-26s %8.2f %8.2f %8.2f   %8.2f %8.2f %8.2f   %s', metrics{m}, R3, G3, ternaryStr(inside, 'yes', 'NO'));
        row = {ev{1}, metrics{m}, R3(1), R3(2), R3(3), G3(1), G3(2), G3(3), inside, NaN, NaN, NaN};
        if withLegacy
            lv = cellfun(@(s) s.(metrics{m}), genSt.FSAE_legacy); L3 = [pq(lv, 10), pq(lv, 50), pq(lv, 90)];
            line = sprintf('%s   legacy %8.2f %8.2f %8.2f', line, L3); row(10:12) = num2cell(L3);
        end
        fprintf('%s\n', line);
        out(end+1, :) = row; %#ok<SAGROW>
    end
end
T = cell2table(out, 'VariableNames', {'event', 'metric', 'real_p10', 'real_p50', 'real_p90', 'gen_p10', 'gen_p50', 'gen_p90', ...
    'gen_median_inside', 'legacy_p10', 'legacy_p50', 'legacy_p90'});
if ~isfolder(fullfile(repo, 'tests', 'results')), mkdir(fullfile(repo, 'tests', 'results')); end
writetable(T, fullfile(repo, 'tests', 'results', 'track_stats_vs_real.csv'));
fprintf('\n%d of %d generated medians inside the real p10-p90 -> tests/results/track_stats_vs_real.csv\n', nnz(T.gen_median_inside), height(T));

function p = localPctl(x, q)
% numpy.percentile (linear), as tools/tracks/compare_gen.py
x = sort(x(~isnan(x)));
if isempty(x), p = NaN; return, end
pos = (numel(x) - 1) * q / 100; lo = floor(pos); f = pos - lo;
p = x(lo + 1);
if lo + 2 <= numel(x), p = p + f * (x(lo + 2) - x(lo + 1)); end
end

function s = ternaryStr(c, a, b)
if c, s = a; else, s = b; end
end
