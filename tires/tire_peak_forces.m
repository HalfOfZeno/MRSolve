function [Fy_peak, Fx_peak] = tire_peak_forces(Fz, tp, camber_deg)
%TIRE_PEAK_FORCES Peak lateral & longitudinal force a single tire can
% produce at vertical load Fz (used directly by the GGV builder -- the
% point-mass model only needs the PEAK grip, not the full slip curve).
%
%   [Fy_peak, Fx_peak] = tire_peak_forces(Fz, tp, camber_deg)
%
%   Fz         : vertical load [N], any size
%   tp         : tire parameter struct
%   camber_deg : OPTIONAL camber leaning TOWARD the turn centre [deg],
%                signed (positive = beneficial camber thrust; see
%                tires/camber_toward_turn.m for how each wheel's value
%                follows from static camber and body roll). Default 0.
%                Affects LATERAL peak mu only:
%                  muy_eff = muy * (1 + tp.camber_stiffness_per_deg * min(c, tp.camber_optimum_deg))
%                so leaning the wrong way REDUCES grip, and the gain stops
%                growing past an optimum lean (placeholder 3 deg).
%                CHANGED 2026-09-24 (independent review R3-L8): this used
%                to be abs(static camber) for every wheel, crediting the
%                inside wheel (whose negative camber leans it AWAY from the
%                turn) and ignoring body roll.
%
% SIMPLIFICATIONS:
%   - LONGITUDINAL (Fx_peak) capacity is camber-insensitive (the real
%     secondary effect is small and poorly characterised).
%   - Linear camber-thrust gain up to an optimum, no load dependence.

if nargin < 3 || isempty(camber_deg), camber_deg = 0; end

Fz = max(Fz, 0);
if isfield(tp, 'model') && strcmp(tp.model, 'mf52')
    % MF 5.2 (Phase 2): the peak of the pure-slip curve is D exactly, plus the
    % camber-thrust shift SVy in the favourable direction (camber_deg > 0 =
    % leaning toward the turn = SAE camber gamma = -camber_deg on that wheel).
    [~, ~, ~, dd] = tireForces(0, 0, Fz, -camber_deg, tp);
    Fy_peak = dd.muy .* Fz + dd.SVy;          % SVy > 0 when leaning toward the turn
    Fx_peak = dd.mux .* Fz;
    return
end

[muy, mux] = tire_mu(Fz, tp);

if isfield(tp, 'camber_stiffness_per_deg') && any(camber_deg(:) ~= 0)
    cOpt = getfield_or(tp, 'camber_optimum_deg', 3.0);   % gain stops rising past this lean
    muy = muy .* (1 + tp.camber_stiffness_per_deg .* min(camber_deg, cOpt));
end

Fy_peak = muy .* Fz;
Fx_peak = mux .* Fz;

end
