function [fit, diag] = fit_restrictor_params(dyno_csv_path, veh, opts)
%FIT_RESTRICTOR_PARAMS Least-squares calibration of the restrictor
% model's breathing factor (and, optionally, restrictor_Cd/pulse_factor)
% against a measured RESTRICTED dyno pull. Added 2026-09-24 -- see
% THEORY_AND_DESIGN_GUIDE.md sec.8.1/18.
%
%   [fit, diag] = fit_restrictor_params(dyno_csv_path, veh, opts)
%
%   dyno_csv_path : path to a 2-column CSV [RPM, Torque_Nm] measured WITH
%                   the FSAE intake restrictor installed (the RESTRICTED
%                   curve -- NOT the same file as ep.dyno_csv_path, which
%                   is the UNRESTRICTED stock curve this whole model is
%                   built from). Do NOT point ep.dyno_restricted_csv_path
%                   at this file either -- that hook bypasses the
%                   restrictor model entirely, which is the opposite of
%                   what calibrating it needs.
%   veh           : a built vehicle struct (build_vehicle()). Every
%                   engine parameter OTHER than the ones being fit
%                   (ambient conditions, isfc/afr, friction coefficients,
%                   the unrestricted curve itself, and any restrictor
%                   field not listed in opts.fit_fields) is held fixed
%                   at whatever veh.engine already has.
%   opts.fit_fields : cellstr, default {'beta'}. May also include
%                   'restrictor_Cd' and/or 'pulse_factor'. Fitting only
%                   'beta' (the default, and what the acceptance test
%                   below uses) does a fine 1-D grid search -- robust,
%                   no local-minimum risk, and matches the reference
%                   Python implementation's own approach. Fitting 2+
%                   fields together uses `fminsearch` instead (a
%                   heuristic, not a guaranteed global optimum -- there
%                   is no dyno-only way to separate Cd from pulse_factor
%                   cleanly, since both scale supply the same way; fit
%                   beta alone unless you have an independent way to
%                   pin down one of the other two).
%   opts.beta_range, opts.Cd_range, opts.pulse_range : search bounds,
%                   default [0.5 1.2], [0.85 1.0], [0.7 1.0].
%
%   fit.beta / fit.restrictor_Cd / fit.pulse_factor : fitted values
%                   (only the ones in opts.fit_fields are changed from
%                   veh.engine's existing value; the others are echoed
%                   back unchanged for convenience).
%   fit.rms_Nm      : RMS torque error over the RPM RANGE PRESENT IN THE
%                   CSV -- see the WARNING below.
%   fit.rpm_range   : [min max] RPM actually present in the CSV.
%
%   diag.rpm, diag.T_measured, diag.T_fit : the data and fitted curve at
%                   those same RPM points, for plotting/inspection.
%
% WARNING: this fit is only valid over fit.rpm_range. Using the fitted
% parameters at any RPM outside that range -- including this codebase's
% own veh.engine.redline_rpm, if it is higher, which it is by default
% (15,500 rpm vs. this project's own digitized restricted-dyno data only
% covering 4,200-9,600 rpm) -- is EXTRAPOLATION of a fit that never saw
% data there. Printed explicitly below every time this function runs.

if nargin < 3 || isempty(opts), opts = struct(); end
if ~isfield(opts, 'fit_fields') || isempty(opts.fit_fields), opts.fit_fields = {'beta'}; end
if ~isfield(opts, 'beta_range'),  opts.beta_range  = [0.5 1.2]; end
if ~isfield(opts, 'Cd_range'),    opts.Cd_range    = [0.85 1.0]; end
if ~isfield(opts, 'pulse_range'), opts.pulse_range = [0.7 1.0]; end

d = readmatrix(dyno_csv_path);
rpm_data = d(:,1)';
T_data   = d(:,2)';
rpm_range = [min(rpm_data), max(rpm_data)];

ep = veh.engine;

fit = struct('beta', ep.beta, 'restrictor_Cd', ep.restrictor_Cd, ...
              'pulse_factor', ep.pulse_factor, 'rpm_range', rpm_range);

rms_fn = @(ep_trial) sqrt(mean((engine_torque_restricted(rpm_data, ep_trial) - T_data).^2));

if isequal(opts.fit_fields, {'beta'})
    % Fine 1-D grid search -- matches the reference implementation and
    % gives a deterministic, reproducible result with no local-minimum
    % risk (this is a single-parameter, monotonic-ish problem).
    betas = opts.beta_range(1) : 0.005 : opts.beta_range(2);
    rms_all = zeros(size(betas));
    for i = 1:numel(betas)
        ep_trial = ep;
        ep_trial.beta = betas(i);
        rms_all(i) = rms_fn(ep_trial);
    end
    [best_rms, i_best] = min(rms_all);
    fit.beta = betas(i_best);
    fit.rms_Nm = best_rms;
else
    % Multi-parameter fit via fminsearch -- heuristic, see the header note.
    x0 = []; lb = []; ub = []; %#ok<NASGU> (bounds enforced by clamping inside the objective)
    for f = opts.fit_fields
        switch f{1}
            case 'beta',          x0(end+1) = ep.beta;          %#ok<AGROW>
            case 'restrictor_Cd', x0(end+1) = ep.restrictor_Cd; %#ok<AGROW>
            case 'pulse_factor',  x0(end+1) = ep.pulse_factor;  %#ok<AGROW>
            otherwise
                error('fit_restrictor_params:badField', 'Unknown fit field ''%s''.', f{1});
        end
    end
    ranges = struct('beta', opts.beta_range, 'restrictor_Cd', opts.Cd_range, 'pulse_factor', opts.pulse_range);
    objective = @(x) rms_fn(apply_fields(ep, opts.fit_fields, clamp_fields(x, opts.fit_fields, ranges)));
    x_fit = fminsearch(objective, x0, optimset('Display', 'off'));
    x_fit = clamp_fields(x_fit, opts.fit_fields, ranges);
    ep_fit = apply_fields(ep, opts.fit_fields, x_fit);
    fit.beta = ep_fit.beta;
    fit.restrictor_Cd = ep_fit.restrictor_Cd;
    fit.pulse_factor = ep_fit.pulse_factor;
    fit.rms_Nm = rms_fn(ep_fit);
end

ep_final = ep;
ep_final.beta = fit.beta;
ep_final.restrictor_Cd = fit.restrictor_Cd;
ep_final.pulse_factor = fit.pulse_factor;
T_fit = engine_torque_restricted(rpm_data, ep_final);

diag = struct('rpm', rpm_data, 'T_measured', T_data, 'T_fit', T_fit);

fprintf('fit_restrictor_params: fitted %s over RPM %.0f-%.0f (RMS = %.3f N*m).\n', ...
    strjoin(opts.fit_fields, ', '), rpm_range(1), rpm_range(2), fit.rms_Nm);
fprintf(['fit_restrictor_params: WARNING -- this fit is valid only over %.0f-%.0f rpm. ', ...
    'Using it at any RPM outside that range (including redline_rpm=%.0f if higher) is ', ...
    'EXTRAPOLATION.\n'], rpm_range(1), rpm_range(2), ep.redline_rpm);

end

function ep_out = apply_fields(ep, fields, values)
ep_out = ep;
for i = 1:numel(fields)
    ep_out.(fields{i}) = values(i);
end
end

function x_out = clamp_fields(x, fields, ranges)
x_out = x;
for i = 1:numel(fields)
    r = ranges.(fields{i});
    x_out(i) = min(max(x(i), r(1)), r(2));
end
end
