function M = bfeModelR0(S, opts)
%BFEMODELR0 The MR003 frame as DATA: named nodes + a member list + tube codes + load sets + rule views.
% Nothing about the frame lives inside the solver (bfeSolveTorsion); change the frame here, or build your own M.
%   M = bfeModelR0(S)          S = MRSolve frameStations output (station positions in mm, X rear / Y left / Z up)
%   M = bfeModelR0(S, opts)
%     opts.topology          'r0' (default: Handoffs/MR003_member_logic_r0.md) | 'legacy80' (frameTorsionFE, 16 Nov 2026,
%                            duplicate lower SIS included, for regression only)
%     opts.bulkheadHalfY     bulkhead corner Y, mm (default S.bh.y). FS T 3.17.7: overall width <= 400 mm drops the
%                            mandatory bulkhead diagonal with a standard IA (overall = 2*halfY + OD)
%     opts.bulkheadDiagonal  true (default) / false
%     opts.tubes             struct overriding tube codes, [OD wall] mm
%   M.nodes    table name, x, y, z, centre (centre = on Y = 0, has no mirror)
%   M.members  table a, b, mirror ('y' = also build the mirror a'-b', 'n' = exactly as written), cls, tube, note
%              Node names ending in '_' are the right-side (-Y) mirror; mirroring toggles the '_' (centre nodes stay).
%   M.loads    front / rear pickup node names (left side; mirrors added by the solver)
%   M.views    rule views for bfeTriangulation (node sets, left side)
%   M.P        every station constant used, with its source
if nargin < 2 || isempty(opts), opts = struct(); end
topo = getf(opts, 'topology', 'r0');
% ---- named constants (each one is a design decision or a sourced value, not a solver detail) ----------------------
P.usisZ  = 375;   % USIS centreline Z at both hoops: frameTorsionFE default (middle of the T 3.15.1 band on MR002E)
P.fupZ   = 412;   % upper FBHS node on the FH: MR002E CAD FUP_Z (T 3.14.1: <= 50 mm below the USIS -> here 37 above)
P.fbZ    = 670;   % FH bracing node: T 3.12.2 <= 50 mm below the FH top surface
P.m3Z    = 660;   % shoulder-harness bar on the MH: T 5.5.5 shoulder-belt angle on the MR002E Percy
if isfield(S, 'harness') && numel(S.harness) == 2       % 16 Nov 2026: frameStations' engine-clearing height, plus the A*
    P.m3Z = S.harness(2) + max(31.75 / 2 - S.tubeR, 0);  % tube's extra radius over the stations' tube (clearance holds as built)
end
P.pmZ    = 513;   % rear-post mid node: MR002E rear lateral height (r0 rule: should follow the rear upper pickup Z)
P.lowDz  = 25;    % F7 / M7 above the hoop base: MR002E lower-pickup nodes
P.postX  = -50;   % front pickup posts (PL, PU) X: MR002E FLFAI X
P.floorX = [800 960];   % floor-X nodes on the lower SIS: MR002E FLOOR_X
P.mbY    = 180;   % MH brace node Y, P.mtY = MH top-corner Y: MR002E main hoop shape
P.mtY    = 150;
r = S.tubeR; base = S.fh.baseZ;
mhx = @(z) S.mh.x + (z - S.mh.baseZ) * tand(S.mh.lean);        % MH leg line in side view (lean about the base)
fx = S.fh.x; fy = S.fh.y; bx = S.bh.x; my = S.mh.y; px = S.post.x; py = S.post.y;
by = getf(opts, 'bulkheadHalfY', S.bh.y);
N = {};
add = @(n, p) [n; {p}];
nd = struct();
nd.BB = [bx by S.bh.z0];            nd.BT = [bx by S.bh.z1];
nd.F1 = [fx fy base];               nd.F7 = [fx fy base + P.lowDz];  nd.F8 = [fx fy P.usisZ];
nd.FUp = [fx fy P.fupZ];            nd.FB = [fx fy P.fbZ];           nd.FT = [fx fy - S.fh.r S.fh.topZ];
t = (P.postX - bx) / (fx - bx);                                     % posts sit ON the straight FBHS members
nd.PL = nd.BB + t * (nd.F1 - nd.BB); nd.PU = nd.BT + t * (nd.FUp - nd.BT);
nd.M1 = [mhx(base) my base];        nd.M7 = [mhx(base + P.lowDz) my base + P.lowDz];  nd.M8 = [mhx(P.usisZ) my P.usisZ];
nd.M3 = [mhx(P.m3Z) my P.m3Z];      nd.MB = [S.mh.braceAt(1) P.mbY S.mh.braceAt(2)];  nd.MT = [S.mh.topSurf(1) P.mtY S.mh.topSurf(2) - r];
nd.PB = [px py base];               nd.PM = [px py P.pmZ];           nd.PT = [px py S.post.zTop];
for k = 1:2                                                          % floor nodes ON the lower SIS line F1 -> M1
    s = (P.floorX(k) - fx) / (nd.M1(1) - fx); nd.(sprintf('FL%d', k)) = nd.F1 + s * (nd.M1 - nd.F1);
end
% ---- tube codes (Handoffs/MR003_member_logic_r0.md section 2) --------------------------------------------------------
in = 25.4;
switch topo
    case 'r0'
        tb = struct('A', [1.250 0.083] * in, 'B', [1.250 0.049] * in, 'B1', [1.000 0.065] * in, ...
                    'C', [1.000 0.049] * in, 'N', [0.750 0.035] * in);
    case 'legacy80'
        tb = struct('A', [25 2.5], 'B', [25.4 1.6], 'C', [25.4 1.24]);
end
if isfield(opts, 'tubes'), f = fieldnames(opts.tubes); for k = 1:numel(f), tb.(f{k}) = opts.tubes.(f{k}); end, end
% ---- members: a, b, mirror, class, tube, note ------------------------------------------------------------------------
switch topo
    case 'r0'
        m = {
        'F1','F7','y','hoop','A','front hoop (T 3.10.1)'; 'F7','F8','y','hoop','A',''; 'F8','FUp','y','hoop','A','';
        'FUp','FB','y','hoop','A',''; 'FB','FT','y','hoop','A',''; 'FT','FT_','n','hoop','A','front hoop top';
        'M1','M7','y','hoop','A','main hoop (T 3.9.1, one piece)'; 'M7','M8','y','hoop','A',''; 'M8','M3','y','hoop','A','';
        'M3','MB','y','hoop','A',''; 'MB','MT','y','hoop','A',''; 'MT','MT_','n','hoop','A','main hoop top';
        'M3','M3_','n','hoop','A','shoulder-harness bar (Table 2 row 1, T 5.5)';
        'BB','BT','y','bulkhead','B','T 3.13'; 'BB','BB_','n','bulkhead','B',''; 'BT','BT_','n','bulkhead','B','';
        'BT','FB','y','bracing','B','FH bracing (T 3.12.1-2)';
        'F8','M8','y','impact','B1','upper SIS (T 3.15.1); B1 for the T 4.1.1 width margin';
        'F1','FL1','y','impact','B','lower SIS (one member F1 -> M1)'; 'FL1','FL2','y','impact','B',''; 'FL2','M1','y','impact','B','';
        'F1','M8','y','impact','B','SIS diagonal';
        'MB','PT','y','bracing','B1','MH brace (T 3.11.1-4)';
        'BB','PL','y','FBHS','C','lower FBHS (T 3.14.1)'; 'PL','F1','y','FBHS','C','';
        'BT','PU','y','FBHS','C','upper FBHS'; 'PU','FUp','y','FBHS','C','';
        'BT','PL','y','FBHS','C','FBHS diagonal, bay 1'; 'PL','FUp','y','FBHS','C','FBHS diagonal, bay 2';
        'PT','M8','y','bracing-support','C','T 3.11.5'; 'M8','PB','y','bracing-support','C','';
        'M1','PB','y','bracing-support','C',''; 'PB','PM','y','bracing-support','C','rear post'; 'PM','PT','y','bracing-support','C','';
        'PL','PU','y','non-primary','N','front pickup post (Step 7b sizes it)';
        'F1','F1_','n','non-primary','N','FH base lateral';
        'F1','FX','y','non-primary','N','cockpit floor X (to centre node FX)'; 'FX','FL2_','y','non-primary','N','';
        'BB','BF','y','non-primary','N','front-box floor X (to centre node BF)'; 'BF','F1_','y','non-primary','N','';
        'BT','BX','y','non-primary','N','front-box top X (to centre node BX)'; 'BX','PU_','y','non-primary','N','';
        'M1','M1_','n','non-primary','N','MH base lateral'; 'PB','PB_','n','non-primary','N','';
        'PM','PM_','n','non-primary','N',''; 'PT','PT_','n','non-primary','N',''};
        if getf(opts, 'bulkheadDiagonal', true)
            m(end+1, :) = {'BB','BT_','n','FBHS','C','bulkhead diagonal (T 3.17.7 if > 400 mm wide)'};
        end
        % centre nodes where a symmetric X-pair crosses Y = 0 (a weld needs a node there: one tube runs, one is cut)
        nd.FX = xcentre(nd.F1, mir(nd.FL2)); nd.BF = xcentre(nd.BB, mir(nd.F1)); nd.BX = xcentre(nd.BT, mir(nd.PU));
        centre = {'FX', 'BF', 'BX'};
    case 'legacy80'
        side = {'BB','BT','B'; 'BB','PL','C'; 'PL','F1','C'; 'BT','PU','C'; 'PU','FUp','C'; 'PL','PU','C'; 'BT','F1','C'; ...
            'BT','FB','B'; 'F1','F7','A'; 'F7','F8','A'; 'F8','FUp','A'; 'FUp','FB','A'; 'FB','FT','A'; ...
            'F1','M1','B'; 'F8','M8','B'; 'F1','M8','B'; 'F1','FL1','C'; 'FL1','FL2','C'; 'FL2','M1','C'; ...
            'M1','M7','A'; 'M7','M8','A'; 'M8','M3','A'; 'M3','MB','A'; 'MB','MT','A'; ...
            'MB','PT','B'; 'PB','PM','C'; 'PM','PT','C'; 'M1','PB','C'; 'PT','M8','C'; 'M8','PB','C'; 'M3','PT','C'; 'M7','PB','C'};
        crs = {'BB','B'; 'BT','B'; 'F1','C'; 'F7','C'; 'FT','A'; 'M1','C'; 'M3','A'; 'MT','A'; 'PB','C'; 'PM','C'; 'PT','C'};
        m = [side(:, 1:2), repmat({'y'}, size(side, 1), 1), repmat({'legacy'}, size(side, 1), 1), side(:, 3), repmat({''}, size(side, 1), 1)];
        for k = 1:size(crs, 1), m(end+1, :) = {crs{k,1}, [crs{k,1} '_'], 'n', 'legacy', crs{k,2}, ''}; end %#ok<AGROW>
        m = [m; {'F7','F1_','y','legacy','C','FH-base A-frame'; 'F1','FL2_','y','legacy','C','floor X (crosses, no node)'; ...
                 'BB','BT_','n','legacy','C','bulkhead diagonal'}];
        centre = {};
end
nm = fieldnames(nd); x = zeros(numel(nm), 3);
for k = 1:numel(nm), x(k, :) = nd.(nm{k}); end
M.nodes = table(nm, x(:, 1), x(:, 2), x(:, 3), ismember(nm, centre), 'VariableNames', {'name', 'x', 'y', 'z', 'centre'});
M.members = cell2table(m, 'VariableNames', {'a', 'b', 'mirror', 'cls', 'tube', 'note'});
M.tubes = tb; M.P = P; M.topology = topo;
M.loads.front = {'F1', 'F8', 'PL', 'PU'};     % front suspension pickup nodes (old frameTorsionFE choice)
M.loads.rear  = {'M1', 'M8', 'PB', 'PT'};     % rear suspension pickup nodes
M.views.FBHS = {'BB', 'BT', 'PL', 'PU', 'F1', 'F7', 'F8', 'FUp'};   % T 3.14.1 / T 1.1.6, side view
M.views.SIS  = {'F1', 'F7', 'F8', 'M1', 'M7', 'M8', 'FL1', 'FL2'};  % T 3.15.1, side view
M.views.MHBS = {'M1', 'M7', 'M8', 'PB', 'PM', 'PT'};                % T 3.11.5, side view (plane not named; side assumed)
end

function p = mir(p), p(2) = -p(2); end
function c = xcentre(a, b), s = a(2) / (a(2) - b(2)); c = a + s * (b - a); c(2) = 0; end
function v = getf(s, f, d), if isfield(s, f), v = s.(f); else, v = d; end, end
