function [mu_y, mu_x] = tire_mu(Fz, tp)
%TIRE_MU Load-sensitive friction coefficients (lateral, longitudinal) at
% vertical load Fz. Shared by pacejka_fx.m, pacejka_fy.m and
% tire_peak_forces.m so the load-sensitivity formula is defined in
% exactly one place instead of being copy-pasted in three files (a
% maintenance risk: the three copies happened to stay consistent, but
% nothing enforced that).
%
%   [mu_y, mu_x] = tire_mu(Fz, tp)
%   Fz : vertical load [N], any size (internally clamped to >= 0)
%   tp : tire parameter struct, see tire_params_default.m
%
% Formula: mu = mu0 * (1 - mu_sens*(Fz/Fz0 - 1)), floored at 0.05 so it
% stays physically sane at very high load (a real tire's friction
% coefficient never goes to zero or negative). This is the standard
% linear tire load-sensitivity model used throughout this codebase.

Fz = max(Fz, 0);
if isfield(tp, 'model') && strcmp(tp.model, 'mf52')
    % MF 5.2: peak friction falls linearly with dfz = (Fz - Fz0)/Fz0 - never
    % saturates the peak FORCE inside the envelope (tire_params_mf52.m)
    dfz = (min(Fz, tp.valid.Fz(2)) - tp.Fz0) ./ tp.Fz0;
    mu_y = max(tp.pDy1 + tp.pDy2 .* dfz, 0.05);
    mu_x = max(tp.pDx1 + tp.pDx2 .* dfz, 0.05);
    return
end
mu_y = max(tp.muy0 .* (1 - tp.muy_sens .* (Fz ./ tp.Fz0 - 1)), 0.05);
mu_x = max(tp.mux0 .* (1 - tp.mux_sens .* (Fz ./ tp.Fz0 - 1)), 0.05);

end
