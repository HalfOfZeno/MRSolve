function L = lsdFromDriveline(dl, rWheel)
%LSDFROMDRIVELINE The locking law of ANY differential type in the clutch-pack
% form both solvers use (8 Nov 2026): dT_max = Tpre + S |Tin| (lsdParams.m).
%
% CONTRACT
%   L = lsdFromDriveline(dl, rWheel)
%   dl      : car.powertrain.driveline (veh.driveline): .diff_type 'open' | 'locked' | 'lsd' | 'clutchpack',
%             .diff_torque_bias_ratio (for 'lsd'), .lsd (struct, for 'clutchpack', see lsdParams.m)
%   rWheel  : loaded wheel radius [m] (forces at the wheels = torques / rWheel)
%   L       : Sd, Sc, SdS, ScS [-], Tpre, TpreS [N m], Fpre, FpreS [N], preloadMax (0/1), spool (0/1),
%             omStick_radps, lockHorizon_s, type (char)
%   'open'   : S = 0, no preload (Guiggiani eq 3.133 with eta_h = 1: equal torques)
%   'locked' : spool = 1 (equal wheel speeds); the 7-DOF uses a finite 1e7 N m cap (codegen: no Inf)
%   'lsd'    : the legacy torque-bias-ratio model, S = (TBR - 1)/(TBR + 1) both ways, static = dynamic, no preload
%              (Guiggiani eq 3.133-3.134; the old transient tanh law had the same magnitude, lockFrac = S)
%   'clutchpack' : lsdParams(dl.lsd)
% Errors: unknown diff_type; 'lsd' with TBR < 1.
if nargin < 2 || isempty(rWheel), error('lsdFromDriveline:radius', 'Pass the wheel radius [m].'); end
type = lower(char(getfield_or(dl, 'diff_type', 'lsd')));
L = struct('type', type, 'Sd', 0, 'Sc', 0, 'SdS', 0, 'ScS', 0, 'Tpre', 0, 'TpreS', 0, 'Fpre', 0, 'FpreS', 0, ...
    'preloadMax', 0, 'spool', 0, 'omStick_radps', 1.0, 'lockHorizon_s', 0.01, 'qssGrid', 161);
switch type
    case 'open'
    case 'locked'
        L.spool = 1; L.Tpre = 1e7; L.TpreS = 1e7;
    case 'lsd'
        tbr = getfield_or(dl, 'diff_torque_bias_ratio', 3.0);
        if ~(isscalar(tbr) && tbr >= 1), error('lsdFromDriveline:tbr', 'diff_torque_bias_ratio must be >= 1 (got %s).', mat2str(tbr)); end
        S = (tbr - 1) / (tbr + 1);
        L.Sd = S; L.Sc = S; L.SdS = S; L.ScS = S;
    case 'clutchpack'
        P = lsdParams(getfield_or(dl, 'lsd', struct()), rWheel);
        for f = {'Sd', 'Sc', 'SdS', 'ScS', 'Tpre', 'TpreS', 'Fpre', 'FpreS', 'preloadMax', 'omStick_radps', 'lockHorizon_s', 'qssGrid'}
            L.(f{1}) = P.(f{1});
        end
        L.params = P;
    otherwise
        error('lsdFromDriveline:type', 'Unknown diff_type ''%s'' (open | locked | lsd | clutchpack).', type);
end
L.Fpre = L.Tpre / rWheel; L.FpreS = L.TpreS / rWheel;
end
