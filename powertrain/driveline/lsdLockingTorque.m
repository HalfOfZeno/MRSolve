function dTmax = lsdLockingTorque(L, Tin, useStatic)
%LSDLOCKINGTORQUE Maximum torque DIFFERENCE a clutch-pack LSD can hold between
% its two output shafts at carrier input torque Tin (8 Nov 2026).
%
% CONTRACT
%   dTmax = lsdLockingTorque(L, Tin)             dynamic (slipping) capacity [N m]
%   dTmax = lsdLockingTorque(L, Tin, true)       static (breakaway) capacity [N m]
%   L   : lsdParams() output (derived fields Sd, Sc, SdS, ScS, Tpre, TpreS, preloadMax)
%   Tin : carrier input torque [N m], any size; > 0 on power, < 0 off power (engine braking)
%   dTmax >= 0, same size as Tin.
% THEORY: Gadola et al. 2021 eq 28 / 39 with a preload (DESIGN.md sec 1.2):
%   additive: dTmax = Tpre + S_drive max(Tin, 0) + S_coast max(-Tin, 0)
%   max     : dTmax = max(Tpre, S_drive max(Tin, 0) + S_coast max(-Tin, 0))
% The slower shaft receives (Tin + dT)/2 and the faster (Tin - dT)/2 (Gadola eq 29-32; Guiggiani eq 3.135:
% on power the slower wheel has the higher torque).
if nargin < 3 || isempty(useStatic), useStatic = false; end
if ~isfield(L, 'Sd'), error('lsdLockingTorque:notDerived', 'Pass lsdParams(...) output (derived gains missing).'); end
if useStatic, Sd = L.SdS; Sc = L.ScS; Tp = L.TpreS; else, Sd = L.Sd; Sc = L.Sc; Tp = L.Tpre; end
ramp = Sd .* max(Tin, 0) + Sc .* max(-Tin, 0);
if L.preloadMax > 0.5
    dTmax = max(Tp, ramp);
else
    dTmax = Tp + ramp;
end
end
