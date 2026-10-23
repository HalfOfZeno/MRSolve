function T = engine_torque_cached(rpm, ep)
%ENGINE_TORQUE_CACHED Restricted engine torque [N*m] at rpm, from a table
% built once per engine parameter set (engine/engine_torque_restricted.m
% evaluated on a 5 rpm grid from 1 rpm to redline, then linear
% interpolation). Same answer as calling engine_torque_restricted.m
% directly to within the interpolation error (~1e-4 relative for these
% smooth curves), at a small fraction of the cost: the restrictor model
% solves one fzero per rpm point and the dyno lookups re-read their CSVs
% on every call, which made the engine curve the dominant cost of
% build_ggv.m / lap_sim.m (independent review R1-L3).
%
%   T = engine_torque_cached(rpm, ep)
%   rpm : any size; values outside [1, redline] are evaluated directly
%   ep  : veh.engine. A table is built for every distinct engine
%         (isequaln on the torque-relevant fields, up to 4 cached), so
%         perturbed engines (sensitivity sweeps, GUI overrides) always
%         get their own table. It is NOT rebuilt if a dyno CSV that ep
%         points to is edited on disk mid-session -- run
%         "clear engine_torque_cached" after editing one. Set
%         ep.torque_cache = false to bypass the table entirely.
%
% See also: engine_torque_restricted.m, wheel_force_at_speed.m.

if isfield(ep, 'torque_cache') && isequal(ep.torque_cache, false)
    T = engine_torque_restricted(rpm, ep);
    return
end

% Small cache (a few engines, most recent first) keyed on the engine
% struct WITHOUT the fields that do not change the torque curve -- so
% launch-rpm, fuel-accounting or gear-search edits reuse the table, and a
% sweep alternating between engines does not rebuild on every call
% (2026-09-24, review R2-L6).
persistent keys grids tables
if isempty(keys), keys = {}; grids = {}; tables = {}; end
key = torqueKey(ep);
k = 0;
for c = 1:numel(keys)
    if isequaln(keys{c}, key), k = c; break; end
end
if k == 0
    rpmGrid = [1, 5:5:ceil(ep.redline_rpm / 5) * 5];
    TGrid   = reshape(engine_torque_restricted(rpmGrid, ep), 1, []);
    keys   = [{key},     keys(1:min(end, 3))];
    grids  = [{rpmGrid}, grids(1:min(end, 3))];
    tables = [{TGrid},   tables(1:min(end, 3))];
    k = 1;
end
rpmGrid = grids{k};  TGrid = tables{k};

T = zeros(size(rpm));
inside = rpm >= rpmGrid(1) & rpm <= rpmGrid(end);
T(inside) = interp1(rpmGrid, TGrid, rpm(inside), 'linear');
if any(~inside(:))
    T(~inside) = engine_torque_restricted(rpm(~inside), ep);
end
end

function key = torqueKey(ep)
% engine fields that cannot affect engine_torque_restricted.m's output
% (used only by the gear search, the launch model, the efficiency model or
% this cache) -- everything else, including redline_rpm (the table's
% range), stays in the key
notTorque = {'launch_rpm', 'launch_rpm_auto', 'min_usable_rpm', 'idle_rpm', 'BSFC_g_per_kWh', ...
             'gasoline_density_kg_per_L', 'gasoline_CO2_kg_per_L', 'E85_CO2_kg_per_L', ...
             'E85_density_kg_per_L', 'torque_cache'};
key = rmfield(ep, notTorque(isfield(ep, notTorque)));
end
