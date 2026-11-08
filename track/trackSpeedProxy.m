function P = trackSpeedProxy(track)
%TRACKSPEEDPROXY Car-independent average-speed proxies of a course (8 Nov
% 2026), the MATLAB twin of the track library's trackstats.speed_proxies
% (tools/tracks/trackstats.py). Used by generateRuleTrack (calibrate =
% 'proxyB') and by trackFeatureStats to put generated and real courses on
% one speed scale without a lap simulation.
%
%   P = trackSpeedProxy(track)      track: build_track schema (s, ds, kappa,
%                                   closed, length), any mesh
%   P.vavgA_mps   v = min(sqrt(mu g / |kappa|), 30 m/s), no longitudinal limit
%   P.vavgB_mps   point-mass QSS: lateral mu g, drive a <= min(0.9 g, P/m / v)
%                 with P/m = 214 W/kg, braking 1.5 g, friction ellipse, 30 m/s
%                 cap; closed = periodic flying lap, open = from rest
%   P.lapB_s, P.vmaxB_mps, P.vminB_mps, P.vB (node speeds), P.s (1 m mesh)
% mu = 1.6, g = 9.81: a GENERIC CV FS car (not MR001 numbers). |kappa| is
% the 3-node (3 m) moving average on a uniform ~1 m mesh (resampled here
% from the heading, exactly as geom.nodes_from_heading), so a generated
% course and a real 1 m course are measured the same way.
U = trackUniformMesh(track);
MU = 1.6; G = 9.81; VCAP = 30.0; A_DRIVE = 0.9 * 9.81; P_M = 214.0; A_BRAKE = 1.5 * 9.81;
s = U.s; ds = U.ds; L = U.length; closed = U.closed; n = numel(s);
ka = movavg3(abs(U.kappa), closed);
vlim = min(sqrt(MU * G ./ max(ka, 1e-9)), VCAP);
use = ds > 0;
TA = sum(ds(use) ./ vlim(use));
reps = 1 + 2 * closed;
vl = repmat(vlim, 1, reps); kk = repmat(ka, 1, reps); dd = repmat(ds, 1, reps); m = numel(vl);
vf = zeros(1, m); vf(1) = closed * vl(1);
for i = 1:m-1
    a = min(A_DRIVE, P_M / max(vf(i), 1.0)) * ellipse(vf(i), kk(i), MU * G);
    vf(i+1) = min(vl(i+1), sqrt(vf(i)^2 + 2 * a * dd(i)));
end
vb = vf;
for i = m-1:-1:1
    a = A_BRAKE * ellipse(vb(i+1), kk(i+1), MU * G);
    vb(i) = min(vb(i), sqrt(vb(i+1)^2 + 2 * a * dd(i)));
end
k0 = floor(reps / 2) * n;
v = vb(k0 + (1:n));
if closed, vseg = 0.5 * (v + [v(2:end), v(1)]); else, vseg = 0.5 * (v + [v(2:end), v(end)]); end
TB = sum(ds(use) ./ max(vseg(use), 0.5));
P = struct('vavgA_mps', L / TA, 'vavgB_mps', L / TB, 'lapB_s', TB, 'vmaxB_mps', max(v), ...
    'vminB_mps', max([min(v(v > 0.5)), 0]), 'vB', v, 's', s);
end

function e = ellipse(vv, kap, ay)
% friction-ellipse share of the grip left for longitudinal acceleration
r = 1 - (vv * vv * kap / ay)^2;
e = sqrt(min(max(r, 0), 1));
end

function y = movavg3(k, closed)
% 3-point centred moving average (numpy 'same' convolution; closed tracks
% wrap, open tracks pad with the end values)
if closed
    kk = [k(end), k, k(1)];
else
    kk = [k(1), k, k(end)];
end
y = (kk(1:end-2) + kk(2:end-1) + kk(3:end)) / 3;
end
