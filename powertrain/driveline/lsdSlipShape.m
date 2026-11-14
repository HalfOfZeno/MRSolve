function sh = lsdSlipShape(tp)
%LSDSLIPSHAPE Normalised pure-longitudinal force-slip curve of the tyre model,
% g(u) = Fx(u * kappaPeak) / Fx,peak with u = kappa / kappaPeak, at the nominal
% load Fz0 (8 Nov 2026). Used by lsdQssAxle.m to place each driven wheel on
% its own slip curve when the diff state is solved in the QSS.
%
% CONTRACT
%   sh = lsdSlipShape(tp)     tp: MF 5.2 tyre (tire_params_mf52 / tire_params_prior); errors otherwise
%   sh.kappaPeak [-], sh.u (1 x n, 0..uMax), sh.g (1 x n, g(0) = 0, max 1 at u = 1), sh.gSlide = g(uMax)
% APPROXIMATION: the curve SHAPE is taken at Fz0 and reused at every load (the peak force and the peak slip both move
% a little with load in MF 5.2); the evaluation runs past the tyre's 0.30 slip validity envelope on purpose (the
% Magic Formula's own sliding branch, Guiggiani 2014 sec 2.10: asymptote D sin(C pi/2)), without clamping.
if ~(isfield(tp, 'model') && strcmp(tp.model, 'mf52'))
    error('lsdSlipShape:tyre', 'Needs the MF 5.2 tyre model (tp.model = ''mf52'').');
end
kk = linspace(0, 0.6, 1201);
Fx = tireForces(zeros(size(kk)), kk, tp.Fz0 * ones(size(kk)), zeros(size(kk)), tp, false);
[Fpk, j] = max(Fx);
if j <= 1 || j >= numel(kk) || ~(Fpk > 0)
    error('lsdSlipShape:noPeak', 'The tyre''s Fx(kappa) has no interior peak on 0..0.6 - check the longitudinal MF parameters.');
end
sh.kappaPeak = kk(j);
sh.u = kk / kk(j);
sh.g = Fx / Fpk;
sh.gSlide = sh.g(end);
end
