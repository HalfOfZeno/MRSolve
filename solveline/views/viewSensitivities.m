function V = viewSensitivities(out)
%VIEWSENSITIVITIES View payload of the evaluate stage 'sensitivities' (stageSensitivities), schema 1 (15 Nov 2026).
%
%   V = viewSensitivities(out)     out = stageSensitivities output
% V (points)
%   .schema 1 .stage 'sensitivities' .specId .specHash .ctx .fidelity .bars .barsAt .baseline
%   .rows   one per lever: .name .id .step .unit .dU .dC (pts per unit) .dEv (1 x 4) .perStepU (pts per one step, signed)
%           .direction .error
%   .order  lever indices sorted by |points per step| (largest first) - the tornado order
%   .eventNames  {Acceleration Skidpad Autocross Endurance}
%   .notes
% Pure reshaping of out: no solver, scorer or file call.
V = struct('schema', 1, 'stage', 'sensitivities', 'specId', char(out.specId), 'specHash', char(out.specHash), ...
    'ctx', out.ctx, 'fidelity', char(out.fidelity), 'bars', char(out.bars), 'barsAt', out.barsAt, 'baseline', out.baseline);
R = out.rows;
rows = struct('name', {}, 'id', {}, 'step', {}, 'unit', {}, 'dU', {}, 'dC', {}, 'dEv', {}, 'perStepU', {}, ...
    'direction', {}, 'error', {});
for k = 1:numel(R)
    rows(k) = struct('name', R(k).name, 'id', R(k).id, 'step', R(k).step, 'unit', R(k).unit, 'dU', R(k).dU, ...
        'dC', R(k).dC, 'dEv', R(k).dEv, 'perStepU', R(k).dU * R(k).step, 'direction', R(k).direction, 'error', R(k).error);
end
V.rows = rows;
m = abs([rows.perStepU]); m(~isfinite(m)) = -Inf;
[~, V.order] = sort(m, 'descend');
V.eventNames = {'Acceleration', 'Skidpad', 'Autocross', 'Endurance'};
V.notes = out.notes;
end
