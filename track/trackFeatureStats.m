function [st, F] = trackFeatureStats(track)
%TRACKFEATURESTATS Feature statistics of a course (8 Nov 2026), the MATLAB
% twin of the track library's tools/tracks/trackstats.py (features +
% summarize): the definitions the FS 2027 recalibration of
% generateRuleTrack was fitted with, so generated and real courses
% (track/real/load_real_track) can be compared on this machine.
%
%   [st, F] = trackFeatureStats(track)     any build_track-schema course
%
% Definitions (on a uniform ~1 m mesh, trackUniformMesh):
%   STRAIGHT  |kappa| < 1/60 1/m (R >= 60 m)
%   CORNER    a run of same-sign |kappa| >= 1/60; runs shorter than 3 m are
%             merged into their longer neighbour (at most 50 merges, as the
%             Python); significant corner: |turn| >= 15 deg; hairpin >= 135 deg
%   apex R    1 / max of the 3-node moving average |kappa| over the corner
%   SLALOM    >= 3 consecutive significant corners of alternating sign, each
%             |turn| <= 90 deg, <= 6 m apart, apex-to-apex chord spacing
%             5-16 m with max/min <= 1.45, net heading change <= 45 deg
%   speed     trackSpeedProxy (generic CV car, proxies A and B)
% Percentiles are numpy's linear interpolation (not prctile). Ties in the
% short-run merge order are broken by position (stable sort); numpy's sort
% is not stable for long lists, so a course can differ from the Python by a
% merged sliver - well below the scatter between courses.
%
% st fields: length_m, pct_straight, pct_corner, n_corners, corners_per_km,
%   n_hairpins, hairpin_share, hairpins_per_km, R_min_apex_m, R_p10_m,
%   R_p50_m, R_p90_m, turn_abs_p50_deg, turn_abs_p90_deg,
%   n_corners_ex_slalom, corners_ex_slalom_per_km, n_tight_R_le_7p5,
%   tight_R_le_7p5_per_km, total_abs_turn_deg_per_km, longest_straight_m,
%   n_straights_ge10m, straight_p50_m, straight_p90_m, n_slaloms,
%   slalom_cones_total, slalom_spacing_mean_m / _min_m / _max_m,
%   vavg_proxyA_mps, vavg_proxyB_mps, lap_proxyB_s, vmax_proxyB_mps, vmin_proxyB_mps
% F: lab (node labels), corners / sig (struct arrays: s0, len, turn_deg,
%   apex_R, apex_i, sign), straights (lengths), slaloms (struct array)
KS = 1 / 60; MIN_RUN = 3.0;
U = trackUniformMesh(track);
s = U.s; k = U.kappa; ds = U.ds; L = U.length; closed = U.closed;
lab = zeros(1, numel(k)); lab(k >= KS) = 1; lab(k <= -KS) = -1;
for it = 1:50
    Rr = runsOf(lab); nr = size(Rr, 1);
    lens = arrayfun(@(q) sum(ds(Rr(q, 2):Rr(q, 3))), 1:nr);
    [~, ord] = sort(lens);
    changed = false;
    for q = ord
        if lens(q) >= MIN_RUN || nr == 1, break, end
        nb = zeros(0, 2);
        if q > 1, nb(end+1, :) = [lens(q-1), Rr(q-1, 1)]; end %#ok<AGROW>
        if q < nr, nb(end+1, :) = [lens(q+1), Rr(q+1, 1)]; end %#ok<AGROW>
        if isempty(nb), break, end
        nb = sortrows(nb); newv = nb(end, 2);                   % the longer neighbour (tie: larger label, as Python's max of tuples)
        if size(nb, 1) == 2 && nb(1, 2) == nb(2, 2), newv = nb(1, 2); end
        lab(Rr(q, 2):Rr(q, 3)) = newv; changed = true;
        break
    end
    if ~changed, break, end
end
Rr = runsOf(lab);
km = movavg3(abs(k), closed);
corners = struct('s0', {}, 'len', {}, 'turn_deg', {}, 'apex_R', {}, 'apex_i', {}, 'sign', {});
straights = zeros(1, 0);
for q = 1:size(Rr, 1)
    a = Rr(q, 2); b = Rr(q, 3); ln = sum(ds(a:b));
    if Rr(q, 1) == 0, straights(end+1) = ln; continue, end %#ok<AGROW>
    [~, j] = max(km(a:b)); ia = a + j - 1;
    corners(end+1) = struct('s0', s(a), 'len', ln, 'turn_deg', rad2deg(sum(k(a:b) .* ds(a:b))), 'apex_R', 1 / km(ia), ...
        'apex_i', ia, 'sign', Rr(q, 1)); %#ok<AGROW>
end
sig = corners(abs([corners.turn_deg]) >= 15);
% slaloms
slaloms = struct('s0', {}, 'n_cones', {}, 'spacing_m', {}, 'spacing_min', {}, 'spacing_max', {}, 'net_deg', {});
i = 1; ns = numel(sig);
while i <= ns - 2
    j = i;
    while j + 1 <= ns
        c0 = sig(j); c1 = sig(j+1); gap = c1.s0 - (c0.s0 + c0.len);
        if c1.sign ~= c0.sign && abs(c1.turn_deg) <= 90 && abs(c0.turn_deg) <= 90 && gap <= 6, j = j + 1; else, break, end
    end
    if j - i + 1 >= 3
        grp = sig(i:j); ai = [grp.apex_i];
        P = [U.x(ai)', U.y(ai)']; sp = hypot(diff(P(:, 1)), diff(P(:, 2)))';
        net = sum([grp.turn_deg]);
        if ~isempty(sp) && min(sp) >= 5 && max(sp) <= 16 && max(sp) / min(sp) <= 1.45 && abs(net) <= 45
            slaloms(end+1) = struct('s0', grp(1).s0, 'n_cones', numel(grp), 'spacing_m', median(sp), ...
                'spacing_min', min(sp), 'spacing_max', max(sp), 'net_deg', net); %#ok<AGROW>
            i = j + 1; continue
        end
    end
    i = i + 1;
end
% summary
straightLen = sum(ds(lab == 0));
if isempty(sig), Rap = NaN; tabs = NaN; else, Rap = [sig.apex_R]; tabs = abs([sig.turn_deg]); end
Sl = straights; if isempty(Sl), Sl = 0; end
S10 = Sl(Sl >= 10);
nc = numel(sig); nh = nnz(tabs >= 135); cones = sum([slaloms.n_cones]);
sp = trackSpeedProxy(track);
st = struct();
st.length_m = L; st.closed = closed;
st.pct_straight = 100 * straightLen / L; st.pct_corner = 100 - st.pct_straight;
st.n_corners = nc; st.corners_per_km = 1000 * nc / L;
st.n_hairpins = nh; st.hairpin_share = nh / max(nc, 1); st.hairpins_per_km = 1000 * nh / L;
st.R_min_apex_m = min(Rap); st.R_p10_m = pctl(Rap, 10); st.R_p50_m = pctl(Rap, 50); st.R_p90_m = pctl(Rap, 90);
st.turn_abs_p50_deg = pctl(tabs, 50); st.turn_abs_p90_deg = pctl(tabs, 90);
st.n_corners_ex_slalom = nc - cones; st.corners_ex_slalom_per_km = 1000 * (nc - cones) / L;
st.n_tight_R_le_7p5 = nnz(Rap <= 7.5); st.tight_R_le_7p5_per_km = 1000 * st.n_tight_R_le_7p5 / L;
st.total_abs_turn_deg_per_km = rad2deg(sum(abs(k) .* ds)) * 1000 / L;
st.longest_straight_m = max(Sl); st.n_straights_ge10m = numel(S10);
if isempty(S10), st.straight_p50_m = 0; st.straight_p90_m = 0; else, st.straight_p50_m = pctl(S10, 50); st.straight_p90_m = pctl(S10, 90); end
st.n_slaloms = numel(slaloms); st.slalom_cones_total = cones;
if isempty(slaloms)
    st.slalom_spacing_mean_m = NaN; st.slalom_spacing_min_m = NaN; st.slalom_spacing_max_m = NaN;
else
    st.slalom_spacing_mean_m = mean([slaloms.spacing_m]); st.slalom_spacing_min_m = min([slaloms.spacing_min]); st.slalom_spacing_max_m = max([slaloms.spacing_max]);
end
st.vavg_proxyA_mps = sp.vavgA_mps; st.vavg_proxyB_mps = sp.vavgB_mps; st.lap_proxyB_s = sp.lapB_s;
st.vmax_proxyB_mps = sp.vmaxB_mps; st.vmin_proxyB_mps = sp.vminB_mps;
F = struct('lab', lab, 'corners', corners, 'sig', sig, 'straights', straights, 'slaloms', slaloms, 'mesh', U);
end

function Rr = runsOf(lab)
% [label, first, last] of every run of equal labels
n = numel(lab); e = [find(diff(lab) ~= 0), n]; b = [1, e(1:end-1) + 1];
Rr = [lab(b)', b', e'];
end

function y = movavg3(k, closed)
if closed, kk = [k(end), k, k(1)]; else, kk = [k(1), k, k(end)]; end
y = (kk(1:end-2) + kk(2:end-1) + kk(3:end)) / 3;
end

function p = pctl(x, q)
% numpy.percentile (linear) of the non-NaN values
x = sort(x(~isnan(x)));
if isempty(x), p = NaN; return, end
pos = (numel(x) - 1) * q / 100; lo = floor(pos); f = pos - lo;
p = x(lo + 1);
if lo + 2 <= numel(x), p = p + f * (x(lo + 2) - x(lo + 1)); end
end
