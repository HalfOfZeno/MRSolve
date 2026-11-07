function T = frameTabCheck(FM, V)
%FRAMETABCHECK Tab length (hole centre to host-tube surface) measured on the frame that is actually built.
%   T = frameTabCheck(FM, V)   FM = frameMacroModel(V), V = the package variables (left-side pickups)
%
% 5 Nov 2026 (MR002F review). The package tab table used to measure each pickup to its WRITTEN tab foot
% (<hp>_TFX/Y/Z). dev_mr002f_build wrote those feet as "pickup minus the window centre" (and the front-bay /
% hoop / post lines), so every tab passed by construction - while frameMacroModel puts the posts where the frame
% topology puts them. RTLI then sat 8 mm from its post axis (inside the tube) and the rear rocker plane missed the
% post, with the table showing 20.0 mm "in window". This check uses the tubes frameMacroModel builds, so the table
% and the CAD can no longer disagree.
%
% Measurement per mount type (each is what the CAD macro MR002F_3_TabsGussets builds):
%   wishbone pivot  the pickup may slide along the arm's pivot axis (the arm rotates about that line, so the slide is
%                   kinematically neutral): tab = distance from the foot to the pivot AXIS - tube radius
%   rocker pivot    the rocker body fixes the clevis plane (normal = rocker axis through the pivot): tab = distance from
%                   the pivot to where that plane cuts the nearest tube axis - radius. No slide (moving a rocker along
%                   its axis moves the pushrod and damper points).
%   two-force link  toe link / damper: tab = pickup to the nearest tube point - radius (link and tube both in the tab
%                   plane, in-plane bearing load)
%   rack end (TRI)  not a tab: the tie-rod inner moves with the rack; the rack housing clamps to the rack lateral
%   footShift       distance between the written foot (<hp>_TF*) and the real one: > 1 mm = the written foot is stale
r = V.TUBE_OD / 2; win = buildTolerance().tab;
roleEl = FM.members.role(FM.elMember); isT = ~strcmp(roleEl, 'engine');
EA = FM.X(FM.E(:, 1), :); EB = FM.X(FM.E(:, 2), :);
P = @(n) [V.([n '_X']) V.([n '_Y']) V.([n '_Z'])];
L = {'FLFAI','wishbone','FLFAI','FLRAI'; 'FLRAI','wishbone','FLFAI','FLRAI'; 'FUFAI','wishbone','FUFAI','FURAI'; ...
     'FURAI','wishbone','FUFAI','FURAI'; 'RLFAI','wishbone','RLFAI','RLRAI'; 'RLRAI','wishbone','RLFAI','RLRAI'; ...
     'RUFAI','wishbone','RUFAI','RURAI'; 'RURAI','wishbone','RUFAI','RURAI'; 'FBCP','rocker','FBCAX',''; ...
     'RBCP','rocker','RBCAX',''; 'RTLI','two-force','',''; 'FDCP','two-force','',''; 'RDCP','two-force','',''; ...
     'TRI','rack end','',''};
n = size(L, 1); tab = nan(n, 1); host = strings(n, 1); note = strings(n, 1); shift = nan(n, 1); foot = nan(n, 3);
for k = 1:n
    nm = L{k, 1}; if ~isfield(V, [nm '_X']), note(k) = "no hardpoint"; continue, end
    p = P(nm);
    switch L{k, 2}
        case 'rack end'
            note(k) = "not a tab: moving rack end - rack housing clamps on the rack lateral"; continue
        case 'wishbone'
            f = FM.loadFoot.([nm '_L']); u = P(L{k, 4}) - P(L{k, 3}); u = u / norm(u);
            d = f - p; s = d * u'; tab(k) = norm(d - s * u) - r; foot(k, :) = f;
            if abs(s) > 0.05, note(k) = sprintf("pickup slides %.1f mm along the pivot axis (neutral)", s); end
        case 'rocker'
            u = [V.([L{k, 3} '_X']) V.([L{k, 3} '_Y']) V.([L{k, 3} '_Z'])]; u = u / norm(u);
            da = (EA - p) * u'; db = (EB - p) * u'; cut = isT & da .* db <= 0 & abs(da - db) > 1e-9;
            best = inf;
            for e = find(cut)'
                q = EA(e, :) + da(e) / (da(e) - db(e)) * (EB(e, :) - EA(e, :));
                if norm(q - p) < best, best = norm(q - p); foot(k, :) = q; end
            end
            tab(k) = best - r;
        case 'two-force'
            f = FM.loadFoot.([nm '_L']); tab(k) = norm(p - f) - r; foot(k, :) = f;
    end
    [~, e] = min(arrayfun(@(i) segDist(EA(i, :), EB(i, :), foot(k, :)) + 1e9 * ~isT(i), 1:size(EA, 1)));
    host(k) = string(FM.members.name{FM.elMember(e)});
    if isfield(V, [nm '_TFX']), shift(k) = norm([V.([nm '_TFX']) V.([nm '_TFY']) V.([nm '_TFZ'])] - foot(k, :)); end
    if tab(k) < 0, note(k) = strtrim(note(k) + " PICKUP INSIDE THE HOST TUBE"); end
end
pass = tab >= win(1) - 1e-6 & tab <= win(2) + 1e-6;
pass(strcmp(L(:, 2), 'rack end')) = true;
T = table(string(L(:, 1)), string(L(:, 2)), host, round(tab, 2), pass, round(shift, 1), note, ...
    'VariableNames', {'pickup', 'mount', 'host', 'tab_mm', 'in_window', 'footShift_mm', 'note'});
end

function d = segDist(a, b, p)
ab = b - a; t = max(0, min(1, ((p - a) * ab') / max(ab * ab', eps))); d = norm(p - (a + t * ab));
end
