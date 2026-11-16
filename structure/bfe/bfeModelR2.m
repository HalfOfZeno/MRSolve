function M = bfeModelR2(S, car, opts)
%BFEMODELR2 MR003 frame r2: PICKUPS FIRST (16 Nov 2026). r1's hoops, bulkhead, side impact and front bay
% (Handoffs/MR003_member_logic_r1.md) with every chassis load point ON a node, and the rear suspension in its own cage
% (user, 16 Nov: "RU/RL FAI ... can form its own rear cage with the diff inside").
%   M = bfeModelR2(S, car)            S = frameStations of the pick, car = the Step 7 car (carHardpoints)
%   M = bfeModelR2(S, car, opts)
%     opts.bulkheadHalfY  184.1 (r1)
%     opts.rear           the rear member logic as data: struct .members (n x 6 cell: a, b, mirror, cls, tube, note) and
%                         optional .nodes (struct name -> [x y z], left side); default: MRSolve's PROVISIONAL cage (below),
%                         to be replaced by the user's r2 member logic
%     opts.standoff_mm    pickup centre to tube centreline (tab), default tubeR + min(car.chassis.pickupStandoff_mm)
%                         (rear cage pickups snap to the cage side plane Y = post.y when the tab window reaches it)
%     opts.rackClampY     rack clamp centres +-Y (default 100: PLACEHOLDER until the Narrco 15T mount faces, item I5)
% Nodes moved / added (left side; mirrors '_' built by bfeBuild):
%   PL / PU  front posts AT FLFAI / FUFAI (minus the tab standoff in Y)    FRP, FDE  front rocker pivot, damper eye
%   RCK      rack clamp node on the tie-rod line                           CL / CU   cage front: RLFAI / RUFAI
%   PB / PM  rear post AT RLRAI / RURAI; PT the post top (stations)       RTL       rear toe-link inner
%   RRP, RDE rear rocker pivot, damper eye                                 ENG_A..D  engine bosses (posed), 2 tubes each
%   DIFF_L / DIFF_R  diff carrier nodes (diff centre +- half width; PLACEHOLDER until the diff unit, item I2)
% Every new load node is triangulated automatically to its three nearest frame nodes (no member closer than 20 deg to
% another at the node, the three not coplanar), class 'mount', tube C; engine bosses get two tubes (r1 rule).
if nargin < 3 || isempty(opts), opts = struct(); end
M = bfeModelR0(S, struct('bulkheadHalfY', getf(opts, 'bulkheadHalfY', 184.1)));
r = S.tubeR; sw = getf(getf(car, 'chassis', struct()), 'pickupStandoff_mm', [15 40]);   % tab standoff window (mm)
so = getf(opts, 'standoff_mm', r + min(sw));
[hpF, hpR] = carHardpoints(car);
nd = struct(); for k = 1:height(M.nodes), nd.(M.nodes.name{k}) = [M.nodes.x(k) M.nodes.y(k) M.nodes.z(k)]; end
centre = M.nodes.name(M.nodes.centre)';
in = @(p) p - [0 so 0] .* sign(p(2));                 % pickup -> tube centreline (tab standoff inboard in Y)
% ---- front: posts on the pickups; the FH-leg nodes at the rear-leg pickups ---------------------------------------------
nd.PL = in(hpF.lower.legPoints(1, :)); nd.PU = in(hpF.upper.legPoints(1, :));
if isfield(S, 'usisZ') && isfinite(S.usisZ)                 % the USIS nodes at the stations' USIS height (r1 drew 375)
    nd.F8(3) = S.usisZ; nd.M8 = [S.mhX(S.usisZ), nd.M8(2), S.usisZ];
end
fl = hpF.lower.legPoints(2, :); fu = hpF.upper.legPoints(2, :);
if abs(fl(1) - S.fh.x) <= 2 * r, nd.F7(3) = fl(3); end   % FLRAI up the FH leg (MR002G: 117 mm above the base) gets the node
if abs(fu(1) - S.fh.x) <= 2 * r && ~isfield(S, 'usisZ'), nd.F8(3) = fu(3); end
% ---- rear: the cage --------------------------------------------------------------------------------------------------
cagePt = @(p) [p(1), cageY(p(2)), p(3)];                 % rear pickups: rails in the cage side plane (Y = post.y)
nd.CL = cagePt(hpR.lower.legPoints(1, :)); nd.CU = cagePt(hpR.upper.legPoints(1, :));
nd.PB = cagePt(hpR.lower.legPoints(2, :)); nd.PM = cagePt(hpR.upper.legPoints(2, :));
nd.PT = [S.post.x, S.post.y, S.post.zTop];
rear = getf(opts, 'rear', []);
if isempty(rear)                                          % MRSolve PROVISIONAL cage (replace with the user's r2 logic)
    rear.members = {
        'M1','CL','y','cage','C','lower rail, MH base -> cage front (RLFAI)'; 'CL','PB','y','cage','C','lower rail -> post base (RLRAI)';
        'M8','CU','y','cage','C','upper rail, MH USIS -> cage front (RUFAI)'; 'CU','PM','y','cage','C','upper rail -> post mid (RURAI)';
        'CL','CU','y','cage','C','cage front post'; 'PB','PM','y','bracing-support','C','rear post'; 'PM','PT','y','bracing-support','C','rear post';
        'M8','CL','y','cage','C','side-bay diagonal 1'; 'CU','PB','y','cage','C','side-bay diagonal 2';
        'CU','PT','y','bracing-support','C','brace-foot triangle'; 'M8','PT','y','bracing-support','C','T 3.11.5 support to the USIS node';
        'MB','PT','y','bracing','B1','MH brace (T 3.11)';
        'PB','PB_','n','non-primary','C','rear lower lateral (diff)'; 'PM','PM_','n','non-primary','C','rear mid lateral (diff)';
        'PT','PT_','n','non-primary','N','rear top lateral'};
end
if isfield(rear, 'nodes'), f = fieldnames(rear.nodes); for k = 1:numel(f), nd.(f{k}) = rear.nodes.(f{k}); end, end
m = table2cell(M.members);
post = {'PB','PM','PT','PB_','PM_','PT_'}; bay = [post, {'M1','M8','MB','M1_','M8_','MB_'}];
isRear = ismember(m(:, 1), bay) & ismember(m(:, 2), bay) & (ismember(m(:, 1), post) | ismember(m(:, 2), post));
m(isRear, :) = [];                                        % r1's post bay goes; the cage replaces it
m = [m; rear.members];
% ---- actuation, rack, toe link, engine, diff nodes ------------------------------------------------------------------
add = {};
add(end+1, :) = {'FRP', hpF.bellcrank.pivot(:)', 'front rocker pivot'}; add(end+1, :) = {'FDE', hpF.damper.chassisPoint(:)', 'front damper eye'};
add(end+1, :) = {'RRP', hpR.bellcrank.pivot(:)', 'rear rocker pivot'}; add(end+1, :) = {'RDE', hpR.damper.chassisPoint(:)', 'rear damper eye'};
add(end+1, :) = {'RTL', in(hpR.tie.inner0(:)'), 'rear toe-link inner'};
t0 = hpF.tie.inner0(:)'; add(end+1, :) = {'RCK', [t0(1), getf(opts, 'rackClampY', 100), t0(3)], 'rack clamp (PLACEHOLDER Y)'};
for k = 1:size(add, 1)
    p = add{k, 2}; if abs(p(2)) < 1, p(2) = 1; end
    nd.(add{k, 1}) = p .* [1 sign(p(2)) 1];               % left side; bfeBuild mirrors
end
B0 = [529.46 539.3 -51; 891.46 546.6 -44.5; 790.96 865.5 88.1; 641.96 865.5 88.1];
G = [B0(:, 2) + 730.0 + getf(S, 'engineShift', 0), -(715.16 - B0(:, 1)), B0(:, 3) + 425.0];
if isfield(S, 'enginePose')
    ep = S.enginePose; pv = ep.pivot_xz; c = cosd(ep.th_deg); s = sind(ep.th_deg);
    dx = G(:, 1) - pv(1); dz = G(:, 3) - pv(2); G(:, 1) = pv(1) + dx * c + dz * s; G(:, 3) = pv(2) - dx * s + dz * c + ep.dz;
end
eng = {'ENG_A', 'ENG_B', 'ENG_C', 'ENG_D'};
for k = 1:4, nd.(eng{k}) = G(k, :); centre{end+1} = eng{k}; end %#ok<AGROW>
nd.DIFF_L = [S.diff.x, S.diff.y + S.diff.half, S.diff.z]; nd.DIFF_R = [S.diff.x, S.diff.y - S.diff.half, S.diff.z];
centre = [centre, {'DIFF_L', 'DIFF_R'}];
% ---- triangulate each load node to the frame ------------------------------------------------------------------------
frameNames = setdiff(fieldnames(nd), [add(:, 1); eng(:); {'DIFF_L'; 'DIFF_R'}]);
for k = 1:size(add, 1), m = [m; tri(add{k, 1}, 3, 'y', add{k, 3})]; end %#ok<AGROW>
for k = 1:4, m = [m; tri(eng{k}, 2, 'n', 'engine boss (r1: two tubes per boss)')]; end %#ok<AGROW>
m = [m; tri('DIFF_L', 3, 'n', 'diff carrier'); tri('DIFF_R', 3, 'n', 'diff carrier')];
% ---- assemble ---------------------------------------------------------------------------------------------------------
nm = fieldnames(nd); x = zeros(numel(nm), 3); for k = 1:numel(nm), x(k, :) = nd.(nm{k}); end
used = unique([m(:, 1); m(:, 2)]); used = regexprep(used, '_$', '');
keep = ismember(nm, used); nm = nm(keep); x = x(keep, :);
M.nodes = table(nm, x(:, 1), x(:, 2), x(:, 3), ismember(nm, centre), 'VariableNames', {'name', 'x', 'y', 'z', 'centre'});
M.members = cell2table(m, 'VariableNames', {'a', 'b', 'mirror', 'cls', 'tube', 'note'});
M.topology = 'r2 (pickups first, provisional cage)'; if isfield(opts, 'rear'), M.topology = 'r2 (pickups first, user cage)'; end
M.loads.front = {'PL', 'PU', 'F1', 'F8'}; M.loads.rear = {'CL', 'CU', 'PB', 'PM'};
M.views.MHBS = {'M1', 'M8', 'MB', 'CL', 'CU', 'PB', 'PM', 'PT'};
M.views.CAGE = {'CL', 'CU', 'PB', 'PM', 'PT'};

    function rows = tri(name, nTube, mirr, note)
        p = nd.(name); sideOK = @(q) sign(q(2)) == sign(p(2)) | abs(q(2)) < 1 | abs(p(2)) < 1;
        cand = {}; d = [];
        for j = 1:numel(frameNames)
            q = nd.(frameNames{j}); qq = q;
            if ~any(strcmp(centre, frameNames{j})) && sign(p(2)) < 0, qq(2) = -q(2); end   % a right-side node's mate
            if ~sideOK(qq), continue, end
            cand{end+1} = frameNames{j}; d(end+1) = norm(qq - p); %#ok<AGROW>
        end
        [d, o] = sort(d); cand = cand(o);
        chosen = {}; dirs = zeros(0, 3);
        for relaxed = [false true]
        if numel(chosen) >= min(2, nTube), break, end
        for j = 1:numel(cand)
            if any(strcmp(chosen, cand{j})), continue, end
            q = nd.(cand{j}); if ~any(strcmp(centre, cand{j})) && sign(p(2)) < 0, q(2) = -q(2); end
            u = (q - p) / max(norm(q - p), eps); if d(j) < 1, continue, end
            if any(acosd(abs(dirs * u')) < 20), continue, end
            if crosses(p, q) && ~relaxed, continue, end     % a weld needs a node where two tubes cross: avoid it
            if size(dirs, 1) == 2 && abs(det([dirs; u])) < 0.15, continue, end
            dirs(end+1, :) = u; chosen{end+1} = cand{j}; %#ok<AGROW>
            if relaxed, note = [note ' (crossing allowed: add a node)']; end %#ok<AGROW>
            if numel(chosen) == nTube, break, end
        end
        end
        rows = cell(numel(chosen), 6);
        for j = 1:numel(chosen)
            b = chosen{j}; if ~any(strcmp(centre, b)) && sign(p(2)) < 0 && ~any(strcmp(centre, name)), b = [b '_']; end
            if any(strcmp(centre, name)) && ~any(strcmp(centre, chosen{j})) && sign(p(2)) < 0, b = [chosen{j} '_']; end
            rows(j, :) = {name, b, mirr, 'mount', 'C', note};
        end
    end

    function hit = crosses(a, b)
        % does the segment a-b pass within 20 mm of an existing member (one not sharing an end with it)?
        hit = false;
        for i = 1:size(m, 1)
            pa = pos(m{i, 1}); pb = pos(m{i, 2});
            for mi = 1:1 + strcmp(m{i, 3}, 'y')
                if mi == 2, pa(2) = -pa(2); pb(2) = -pb(2); end
                if min([norm(pa - a), norm(pa - b), norm(pb - a), norm(pb - b)]) < 1, continue, end
                if segDist(a, b, pa, pb) < 30, hit = true; return, end
            end
        end
    end
    function q = pos(n)
        if endsWith(n, '_'), q = nd.(n(1:end-1)); q(2) = -q(2); else, q = nd.(n); end
    end
    function y = cageY(py)                                % when the tab window reaches it, else the plain standoff
        if abs(abs(py) - (S.post.y + r)) <= max(sw) + 5, y = sign(py) * S.post.y; else, y = py - sign(py) * so; end
    end
end

function d = segDist(p1, q1, p2, q2)
% shortest distance between segments p1-q1 and p2-q2 (Ericson, Real-Time Collision Detection 5.1.9)
d1 = q1 - p1; d2 = q2 - p2; r = p1 - p2; a = d1 * d1'; e = d2 * d2'; f = d2 * r';
c = d1 * r'; b = d1 * d2'; den = a * e - b * b;
if den > 1e-9, s = min(max((b * f - c * e) / den, 0), 1); else, s = 0; end
t = (b * s + f) / e;
if t < 0, t = 0; s = min(max(-c / a, 0), 1); elseif t > 1, t = 1; s = min(max((b - c) / a, 0), 1); end
d = norm((p1 + s * d1) - (p2 + t * d2));
end

function v = getf(s, f, d), if isstruct(s) && isfield(s, f), v = s.(f); else, v = d; end, end
