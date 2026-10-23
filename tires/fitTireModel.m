function [tp, fit] = fitTireModel(data, tp0, opts)
%FITTIREMODEL Fit the MF 5.2 lateral (and optionally longitudinal) parameters
% of tire_params_mf52.m to measured data - for the day the team has Hoosier /
% TTC data. Uses lsqnonlin (Optimization Toolbox).
%
%   [tp, fit] = fitTireModel(data)            start from tire_params_mf52()
%   [tp, fit] = fitTireModel(data, tp0, opts)
%
%   data : table or struct with columns/fields
%            Fz [N], alpha_deg [deg], Fy [N]   (required for the lateral fit)
%            gamma_deg [deg]                    (optional, default 0)
%            kappa [-], Fx [N]                  (optional: longitudinal fit)
%          Any de-identified/scaled data works - only ratios matter.
%   opts : .lateral (default true), .longitudinal (default: true if Fx given),
%          .weights (per-row), .display ('off' | 'iter')
%
%   tp   : fitted parameter struct (same fields as tire_params_mf52.m)
%   fit  : .rmsFy, .rmsFx [N], .paramsY / .paramsX (names + values),
%          .resnorm, .exitflag, plus fit.check = tireModelChecks(tp)
%
% Parameters fitted (lateral): pCy1 pDy1 pDy2 pEy1 pEy2 pKy1 pKy2 pHy1 pVy1,
% plus pDy3 pHy3 pKy3 pVy3 pVy4 when gamma_deg varies in the data.
% Longitudinal: pCx1 pDx1 pDx2 pEx1 pKx1 pKx2 pKx3.
% Bounds keep every parameter physically sane (C in [1, 2.5], mu > 0, E <= 1).
if nargin < 2 || isempty(tp0), tp0 = tire_params_mf52(); end
if nargin < 3, opts = struct(); end
if istable(data), data = table2struct(data, 'ToScalar', true); end
Fz = data.Fz(:); al = data.alpha_deg(:); Fy = data.Fy(:);
if isfield(data, 'gamma_deg'), ga = data.gamma_deg(:); else, ga = zeros(size(Fz)); end
w = getfield_or(opts, 'weights', ones(size(Fz))); w = w(:);
doX = getfield_or(opts, 'longitudinal', isfield(data, 'Fx') && isfield(data, 'kappa'));
disp_ = getfield_or(opts, 'display', 'off');
tp = tp0;
fit = struct();
lsqOpts = optimoptions('lsqnonlin', 'Display', disp_, 'MaxFunctionEvaluations', 5000, 'FunctionTolerance', 1e-10);
% ---- lateral ----
namesY = {'pCy1', 'pDy1', 'pDy2', 'pEy1', 'pEy2', 'pKy1', 'pKy2', 'pHy1', 'pVy1'};
lbY = [1.0 0.5 -1.5 -3 -3 5 0.5 -0.2 -0.2];  ubY = [2.5 3.0 0.5 1 1 60 6 0.2 0.2];
if numel(unique(round(ga, 2))) > 1
    namesY = [namesY, {'pDy3', 'pHy3', 'pKy3', 'pVy3', 'pVy4'}];
    lbY = [lbY, 0 -1 0 -10 -5]; ubY = [ubY, 60 1 1 0 5];
end
x0 = cellfun(@(n) tp.(n), namesY);
resY = @(x) w .* (evalY(x, namesY, tp, al, Fz, ga) - Fy);
[x, resnorm, ~, exitflag] = lsqnonlin(resY, x0, lbY, ubY, lsqOpts);
for k = 1:numel(namesY), tp.(namesY{k}) = x(k); end
fit.paramsY = cell2struct(num2cell(x(:)), namesY(:), 1);
fit.rmsFy = sqrt(mean((evalY(x, namesY, tp, al, Fz, ga) - Fy).^2));
fit.resnormY = resnorm; fit.exitflagY = exitflag;
% ---- longitudinal ----
if doX
    kp = data.kappa(:); Fx = data.Fx(:);
    namesX = {'pCx1', 'pDx1', 'pDx2', 'pEx1', 'pKx1', 'pKx2', 'pKx3'};
    lbX = [1.0 0.5 -1.5 -3 5 -5 -1]; ubX = [2.5 3.0 0.5 1 80 5 2];
    x0 = cellfun(@(n) tp.(n), namesX);
    resX = @(x) w .* (evalX(x, namesX, tp, kp, Fz) - Fx);
    [x, resnorm, ~, exitflag] = lsqnonlin(resX, x0, lbX, ubX, lsqOpts);
    for k = 1:numel(namesX), tp.(namesX{k}) = x(k); end
    fit.paramsX = cell2struct(num2cell(x(:)), namesX(:), 1);
    fit.rmsFx = sqrt(mean((evalX(x, namesX, tp, kp, Fz) - Fx).^2));
    fit.resnormX = resnorm; fit.exitflagX = exitflag;
end
tp.name = [tp0.name ' - FITTED ' char(datetime('now', 'Format', 'yyyy-MM-dd'))];
tp.muy0 = tp.pDy1; tp.mux0 = tp.pDx1;
fit.check = tireModelChecks(tp);
end

function Fy = evalY(x, names, tp, al, Fz, ga)
for k = 1:numel(names), tp.(names{k}) = x(k); end
[~, Fy] = tireForces(al, zeros(size(al)), Fz, ga, tp);
end
function Fx = evalX(x, names, tp, kp, Fz)
for k = 1:numel(names), tp.(names{k}) = x(k); end
Fx = tireForces(zeros(size(kp)), kp, Fz, zeros(size(kp)), tp);
end
