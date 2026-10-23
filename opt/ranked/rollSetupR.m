function s = rollSetupR(rp, mr, rcHeight, lltd, rollGradient)
%ROLLSETUPR Springs from the target ride frequencies, then front and rear
% anti-roll bars that give the target elastic front roll-stiffness share
% (LLTD) and roll gradient (deg/g). mr, rcHeight: [front rear] (mm).
% Roll stiffness in N m/deg.
axles = {'front', 'rear'};
track = [rp.trackFront, rp.trackRear];
for i = 1:2
    s.spring(i) = springSetupR(rp, axles{i}, mr(i));
end
wheelRate = [s.spring.springRate] .* mr.^2;
springRoll = wheelRate .* track.^2 / 2 / 1e3 * pi / 180;
hRollAxis = rcHeight(1) + (rcHeight(2) - rcHeight(1)) * (1 - rp.frontWeightFraction);
rollMoment = rp.mass * rp.g * (rp.cgHeight - hRollAxis) / 1e3;
share = [lltd, 1 - lltd];
K = max([rollMoment / rollGradient, springRoll ./ share]) * share;
s.arb = K - springRoll;
s.rollStiffness = K;
s.lltd = K(1) / sum(K);
s.rollGradient = rollMoment / sum(K);
s.wheelRate = wheelRate;
end
