function e = stageError(d, stage)
%STAGEERROR Non-negative distance of metric d.(stage.metric) from its
% target: 'value' |x - t|, 'band' distance outside [lo hi], 'floor' amount
% above the floor (lower is better down to the floor).
x = d.(stage.metric);
t = stage.target;
switch stage.type
    case 'value', e = abs(x - t);
    case 'band',  e = max([t(1) - x, x - t(2), 0]);
    case 'floor', e = max(x - t, 0);
end
end
