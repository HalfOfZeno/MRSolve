function [Fz, alpha_deg, kappa, gamma_deg, flags] = tireValidity(Fz, alpha_deg, kappa, gamma_deg, tp)
%TIREVALIDITY Clamp tyre-model inputs to the model's stated validity
% envelope and report (once per session) when clamping happened. Every
% force function calls this, so a lap can never silently evaluate the tyre
% where the model means nothing.
persistent warned
if isempty(warned), warned = false; end
v = tp.valid;
flags = struct('Fz', false, 'alpha', false, 'kappa', false, 'camber', false);
if any(Fz(:) < 0)
    Fz = max(Fz, 0);                                    % lifted wheel: zero force, no warning
end
hi = Fz > v.Fz(2);
if any(hi(:)), flags.Fz = true; Fz(hi) = v.Fz(2); end   % low loads are fine (forces -> 0), only cap the top
if any(abs(alpha_deg(:)) > v.alpha_deg), flags.alpha = true; alpha_deg = max(min(alpha_deg, v.alpha_deg), -v.alpha_deg); end
if any(abs(kappa(:)) > v.kappa), flags.kappa = true; kappa = max(min(kappa, v.kappa), -v.kappa); end
lo = gamma_deg < v.camber_deg(1); hg = gamma_deg > v.camber_deg(2);
if any(lo(:) | hg(:)), flags.camber = true; gamma_deg(lo) = v.camber_deg(1); gamma_deg(hg) = v.camber_deg(2); end
if ~warned && (flags.Fz || flags.alpha || flags.kappa || flags.camber)
    warned = true;
    what = {}; if flags.Fz, what{end+1} = sprintf('Fz > %g N', v.Fz(2)); end
    if flags.alpha, what{end+1} = sprintf('|slip angle| > %g deg', v.alpha_deg); end
    if flags.kappa, what{end+1} = sprintf('|slip ratio| > %g', v.kappa); end
    if flags.camber, what{end+1} = sprintf('camber outside [%g, %g] deg', v.camber_deg); end
    warning('tireValidity:clamped', ['Tyre model evaluated outside its validity envelope (%s) - inputs were clamped. ', ...
        'Shown once per session; see tire_params_mf52.m.'], strjoin(what, ', '));
end
end
