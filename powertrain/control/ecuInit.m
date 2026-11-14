function S = ecuInit(E, M, dt)
%ECUINIT State of the ECU traction / launch-control model (8 Nov 2026).
% CONTRACT  S = ecuInit(E, M, dt)
%   E  : ecuParams(...) output;  M : transientBuildModel(...) output;  dt : the solver step [s] (> 0)
%   S  : struct carried by ecuTractionControl.m between steps (E inside, sample clock, filter / integrator states,
%        the cut-request FIFO that models the latency, the realised cut)
if ~(isscalar(dt) && dt > 0), error('ecuInit:dt', 'dt must be a positive scalar [s].'); end
S = struct();
S.E = E; S.dt = dt; S.t = 0; S.tNext = 0;
if M.driveRear, S.iD = [3 4]; S.iU = [1 2]; else, S.iD = [1 2]; S.iU = [3 4]; end
S.vMeas = [0 0];                     % filtered driven-wheel speeds [m/s]
S.vRef = 0;                          % undriven-wheel reference speed [m/s]
S.integ = 0; S.fCmd = 0; S.fAct = 0;
% FIFO long enough for the largest delay (ecuDelay + one firing interval at 1000 rpm)
nBuf = ceil((E.ecuDelay_s + 30 / 1000) / dt) + 2;
S.buf = zeros(1, nBuf); S.head = 1;
S.armed = false;
S.slip = 0; S.err = 0; S.kp = 0; S.launching = false;
% launch torque limit (LC map): 'auto' = cut the 1st-gear launch wheel torque down to the driven axle's peak traction
% at the launch acceleration, from the model's own tyre and loads (two fixed-point passes on the squat transfer)
if ischar(E.launchCutFloor)
    if M.driveRear, iD = [3 4]; else, iD = [1 2]; end
    W = (M.Ws + M.Wu); Wd = sum(W(iD)); a = 0;
    for it = 1:3
        if M.driveRear, Wdyn = Wd + M.m * a * M.h / M.L; else, Wdyn = Wd - M.m * a * M.h / M.L; end
        Fz = max(Wdyn / 2, 1);
        [~, ~, ~, d] = tireForces(0, 0, min(Fz, M.tpLim(1)), 0, M.tp, false);
        Fcap = 2 * d.mux * Fz * E.launchCalibration;
        a = Fcap / M.m;
    end
    Tw = lut1(M.rpmGrid0, M.rpmGridD, M.Twot, M.launchRpm) * M.ratio(1) * M.eta;
    S.E.launchCutFloor = min(max(1 - Fcap * M.R / max(Tw, 1), 0), E.cutMax);
    if E.cutLevels > 0, S.E.launchCutFloor = min(ceil(S.E.launchCutFloor * E.cutLevels) / E.cutLevels, E.cutMax); end   % a realisable level at or above: torque at or under the peak
end
end
