function [KphiFront, KphiRear, pctFront] = computeRollStiffness(vp, wheelRateFront, wheelRateRear)
%COMPUTEROLLSTIFFNESS Front/rear roll stiffness (N*m per degree of chassis
%   roll) from wheel rate (springs) plus any anti-roll bar, and the
%   resulting front roll-stiffness percentage (the number teams actually
%   tune to shift handling balance).
%
%   wheelRateFront/Rear: N/mm (= spring rate * installRatio; see
%   computeMotionRatios.m and main/runDesignAnalysis.m for how these are
%   produced from the sweep's motion-ratio curve - wheel rate varies across
%   travel for a non-linear-install-ratio suspension, so pass in whatever
%   travel point you want the stiffness balance AT, e.g. ride height).
%
%   Derivation: modelling each axle as two wheel springs of rate K_w
%   separated by track t, a small roll angle phi (radians) deflects each
%   wheel by (t/2)*phi, giving a resisting moment M = 2 * [K_w*(t/2)*phi] *
%   (t/2) = K_w * t^2 * phi / 2, i.e. K_phi = K_w * t^2 / 2 (per radian).
%   An anti-roll bar adds roll stiffness directly (its own torque/angle
%   rate) without adding any vertical (1-wheel-bump) wheel rate, which is
%   exactly why it is the standard tool for changing handling balance
%   without changing ride quality.
KphiFront = axleRollStiffness(wheelRateFront, vp.trackFront, vp.arbStiffnessFront);
KphiRear  = axleRollStiffness(wheelRateRear,  vp.trackRear,  vp.arbStiffnessRear);
pctFront = 100 * KphiFront / (KphiFront + KphiRear);
end

function Kphi = axleRollStiffness(wheelRate_Npermm, track_mm, arb_Nm_per_deg)
Kphi_springs_Nm_per_rad = wheelRate_Npermm * 1000 * (track_mm/1000)^2 / 2;
Kphi_springs_Nm_per_deg = Kphi_springs_Nm_per_rad * pi / 180;
Kphi = Kphi_springs_Nm_per_deg + arb_Nm_per_deg;
end
