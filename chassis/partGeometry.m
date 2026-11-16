function G = partGeometry(S, which)
%PARTGEOMETRY Team CAD parts as point clouds in the car frame (3 Nov 2026), placed by the frame stations S.
%   G = partGeometry(S, 'engine' | 'diff' | 'rack' | 'damper')   -> N x 3 points, mm, car frame
% Sources (team STEP files, sampled edges / tessellation, decimated 3-5 mm; chassis/data/*.csv in the PART frame):
%   engine  CBR600RR_2006.STEP; placement from EngineMounting.STEP: the four mount bosses map onto the MR002E mounts
%           ENG_A..D with  carX = engY + 730.0 + dX,  carY = 715.16 - engX,  carZ = engZ + 425.0  (dX = engine shift of S)
%   diff    DVT-DIFF-A-1.STEP (Drexler); part X = the output axis -> car Y with the sprocket carrier at part X -141.36 on
%           CAD Y -115.8 (MR002E skeleton, +Y right) = MRSolve Y +115.8 (left) after the 16 Nov mirror; centre (S.diff.x, -25.6, S.diff.z)
%   rack    15T-11.4_NARRco_Rack_V2.STEP; part X = rack axis -> car Y, pinion at the part origin (placement by the caller)
%   damper  Ohlins_TTX25_Shock_50mm.STEP; part Y = damper axis, top eye at the origin (placement by the caller)
persistent cache
if isempty(cache), cache = struct(); end
files = struct('engine', 'CBR600RR_engine_frame.csv', 'diff', 'DrexlerDiff_DVT-DIFF-A-1_frame.csv', ...
               'rack', 'Narrco15T114_rack_frame.csv', 'damper', 'OhlinsTTX25_frame.csv');
if ~isfield(cache, which)
    f = fullfile(fileparts(mfilename('fullpath')), 'data', files.(which));
    if ~isfile(f), G = []; return; end
    cache.(which) = readmatrix(f);
end
P = cache.(which);
if strcmp(which, 'engine') && ~getfield_or(S, 'keepStockThrottles', false)
    % 16 Nov 2026 (intake / exhaust rev B, section 0 and 5.1): the CBR600RR model carries the STOCK throttle bodies (car
    % X 1316-1425, Z 550-629, Y -158..+182 at the base pose); they come off for the FS intake (CV 1.7.1: one throttle,
    % upstream of the restrictor), so their points are phantom metal for every clearance check. Engine-frame box:
    % engY = X - 730, engZ = Z - 425, engX = Y + 715.16
    tb = P(:, 2) >= 586 & P(:, 2) <= 695 & P(:, 3) >= 125 & P(:, 3) <= 204 & P(:, 1) >= 557.2 & P(:, 1) <= 897.2;
    P = P(~tb, :);
end
switch which
    case 'engine'
        dX = getfield_or(S, 'engineShift', 0);
        G = [P(:, 2) + 730.0 + dX, -(715.16 - P(:, 1)), P(:, 3) + 425.0];   % 16 Nov 2026: CAD +Y right -> MRSolve Y left (mirror)
        if isfield(S, 'enginePose')                    % 16 Nov 2026: pitch about the countershaft, then height
            ep = S.enginePose; pv = ep.pivot_xz; c = cosd(ep.th_deg); s = sind(ep.th_deg);
            dx = G(:, 1) - pv(1); dz = G(:, 3) - pv(2);
            G(:, 1) = pv(1) + dx * c + dz * s; G(:, 3) = pv(2) - dx * s + dz * c + ep.dz;
        end
    case 'diff'
        G = [S.diff.x + P(:, 2), -(25.6 + P(:, 1)), S.diff.z + P(:, 3)];   % 16 Nov 2026: mirrored to Y left (sprocket carrier at +115.8)
    otherwise
        G = P;
end
end
