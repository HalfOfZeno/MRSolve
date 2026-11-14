function [cut, S] = ecuTractionControl(S, x, gear, thr, M)
%ECUTRACTIONCONTROL One solver step of an ignition-cut traction / launch
% control (MaxxECU-class) acting on the 7-DOF model (8 Nov 2026, DESIGN.md sec 2).
%
% CONTRACT
%   [cut, S] = ecuTractionControl(S, x, gear, thr, M)
%   S     : ecuInit(E, M, dt) state (returned updated); call once per solver step of S.dt
%   x     : the 7-DOF state (wheel spins x(13:16) [rad/s] are what the ECU senses)
%   gear  : engaged gear;  thr : driver throttle 0..1;  M : transientBuildModel output
%   cut   : ignition-cut fraction 0..E.cutMax the engine REALISES this step (pass max(cut, shiftCut) as ctrl(5))
%   S.slip, S.err, S.kp, S.launching : the ECU's view at its last sample (for logging)
%   TC off (S.E.tc false) returns cut = 0 and leaves S unchanged.
%
% MODEL (sampled-data ECU, every E.ecuPeriod_s):
%   sensing    v_i = omega_i R, first-order filtered (E.wheelSpeedFilter_s); v_ref = mean undriven wheel speed;
%              slip = (v_driven - v_ref) / max(v_ref, vMinRef), v_driven = max or mean of the two driven wheels
%   law        PI on e = slip - target with conditional-integration anti-windup, clamped to [0, cutMax];
%              auto gains from the plant (integrator + delay): Kp = wc I_eff V' / (R T_wheel), Ki = Kp wc / 4,
%              wc = bandwidthFactor / tau_total, tau_total = Ts/2 + delay + filter + pattern lag
%              (I_eff = the driven wheels' spin inertia + eta Ie G^2 when the clutch is engaged; T_wheel = thr x the
%              WOT wheel torque at the engine's rpm)
%   launch     while launching (1st gear, clutch slipping at the launch rpm): the launch slip target and the pre-armed
%              cut floor E.launchCutFloor (the pattern is already running before the clutch is released)
%   actuation  the request is quantised to cutLevels steps, waits ecuDelay + one firing interval (30/rpm, 4-cyl
%              4-stroke) in a FIFO, then the engine realises the pattern AVERAGE: first-order lag of half the
%              pattern period, tau = cutLevels * 30/rpm / 2
% Heissing & Ersoy 2011 sec 3.3.7.3 (TCS with engine intervention, MTCS); Genta 1997 sec 2.5 (the mu(slip) peak and
% the run-away beyond it, eq 2.14); sources for every default in ecuParams.m.
E = S.E; dt = S.dt;
if ~E.tc
    cut = 0; return
end
gear = min(max(round(gear), 1), M.nGears);
ratio = M.ratio(gear);
omAx = 0.5 * (x(S.iD(1) + 12) + x(S.iD(2) + 12));
rpmWheel = max(omAx, 0) * ratio * 60 / (2 * pi);
launching = (gear == 1) && rpmWheel < M.launchRpm;
if launching, rpm = M.launchRpm; else, rpm = max(min(rpmWheel, M.redline + 400), M.idleRpm); end
firing = 30 / max(rpm, 1000);                              % s between firings (4-cylinder 4-stroke)
tauPat = max(E.cutLevels, 1) * firing / 2;                 % pattern-average lag
% ---- ECU sample ----
if S.t >= S.tNext - 1e-12
    Ts = E.ecuPeriod_s;
    S.tNext = S.tNext + Ts;
    v = x(13:16).' * M.R;
    a = Ts / (E.wheelSpeedFilter_s + Ts);
    S.vMeas = S.vMeas + a * (v(S.iD) - S.vMeas);
    S.vRef = S.vRef + a * (mean(v(S.iU)) - S.vRef);
    if strcmpi(E.slipSignal, 'max'), vD = max(S.vMeas); else, vD = mean(S.vMeas); end
    Vd = max(S.vRef, E.vMinRef_mps);
    S.slip = (vD - S.vRef) / Vd;
    if launching, tgt = E.launchSlipTarget; else, tgt = E.slipTarget; end
    e = S.slip - tgt;
    if isempty(E.kp)
        tauTot = Ts / 2 + E.ecuDelay_s + firing + E.wheelSpeedFilter_s + tauPat;
        wc = E.bandwidthFactor / tauTot;
        Tw = max(thr * lut1(M.rpmGrid0, M.rpmGridD, M.Twot, rpm) * ratio * M.eta, 1);
        Ieff = M.Iw(S.iD(1)) + M.Iw(S.iD(2));
        if ~launching, Ieff = Ieff + M.eta * M.Ie * ratio^2; end
        Kp = wc * Ieff * Vd / (M.R * Tw); Ki = Kp * wc / 4;
    else
        Kp = E.kp; Ki = E.ki;
    end
    fRaw = Kp * e + S.integ;
    if (fRaw > 0 && fRaw < E.cutMax) || (fRaw >= E.cutMax && e < 0) || (fRaw <= 0 && e > 0)
        S.integ = max(S.integ + Ki * e * Ts, 0);
    end
    f = min(max(Kp * e + S.integ, 0), E.cutMax);
    if launching && E.launch && S.vRef < E.launchEnd_mps, f = max(f, S.E.launchCutFloor); end
    if E.cutLevels > 0, f = round(f * E.cutLevels) / E.cutLevels; end
    S.fCmd = min(f, E.cutMax);
    S.err = e; S.kp = Kp; S.launching = launching;
    if ~S.armed && launching && E.launch && S.E.launchCutFloor > 0
        S.buf(:) = S.fCmd; S.fAct = S.fCmd;                % LC: the pattern runs before the clutch is released
    end
    S.armed = true;
end
% ---- actuation: latency FIFO, then the pattern average ----
nB = numel(S.buf);
S.buf(S.head) = S.fCmd;
nDel = min(round((E.ecuDelay_s + firing) / dt), nB - 1);
iDel = mod(S.head - 1 - nDel, nB) + 1;
fDel = S.buf(iDel);
S.head = mod(S.head, nB) + 1;
S.fAct = S.fAct + (fDel - S.fAct) * min(dt / max(tauPat, dt), 1);
S.t = S.t + dt;
cut = S.fAct;
end
