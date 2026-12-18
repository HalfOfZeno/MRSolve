function [xdot, out] = transientDerivs(x, ctrl, M)
%TRANSIENTDERIVS State derivatives of the 7-DOF two-track vehicle model.
%
%   [xdot, out] = transientDerivs(x, ctrl, M)
%   x    : 28 states (see transientStateNames.m):
%          X Y psi (ground frame), u v r (body velocities, yaw rate),
%          z phi theta (heave up, roll left-down +, pitch nose-down +),
%          zdot phidot thetadot, omega_FL..RR (wheel spins),
%          Fy_FL..RR (relaxed lateral tyre forces), kappa_FL..RR (relaxed
%          longitudinal slip ratios), T_FL..RR (tyre bulk temperatures, C)
%   ctrl : [delta_rad, throttle 0..1, brake 0..1, gear, torqueCut 0/1,
%           FxTotPrev, holdSpeed 0/1] (1 x 7). FxTotPrev is the previous
%          evaluation's total longitudinal force (anti-geometry share; pass
%          0). holdSpeed = 1 means an unmodelled force holds the speed (the
%          constrained yaw-moment-diagram evaluation): no longitudinal load
%          transfer or pitch moment from the tyre Fx.
%   M    : transientBuildModel(car)
%   out  : forces / slips / loads / rpm etc. for logging
%
% Equations (SI, corner order FL FR RL RR, sgn = +1 left / -1 right; x
% forward, y left, z up; corner positions x_i about the SPRUNG CG):
%   suspension  w_i = z - xs_i*theta - y_i*phi (body corner up), travel_i = -w_i
%               F_spring_i = max(Ws_i + int kw(travel) dtravel, 0)  (a coil
%               spring cannot pull), F_susp_i = F_spring + Fd(-wdot) + ARB + bump stop
%   tyre load   Fz_i = Wu_i + F_susp_i + lateral transfer + longitudinal
%               transfer, never below zero; a lifted wheel's deficit is
%               taken off the force that corner applies to the body (the
%               unsprung mass hangs on the droop stop)
%   lateral     sprung part of the axle lateral force through the roll
%   transfer    centre, (Fy_axle - 2 mu ay) hRC / t, plus the unsprung part
%               2 mu ay zU / t straight to the tyres
%   longitud.   the sprung share Fx ms/m acts at hs: anti-dive / anti-lift /
%   transfer    anti-squat fraction PER AXLE straight to the tyres, the rest
%               through pitch; the unsprung share Fx mu/m acts at zU straight
%               to the tyres
%   slips       alpha_i = atan2(-Vy_i, Vx_i) with delta_i = delta + toe,
%               kappa_ss,i = (omega_i*R - Vx_i)/Vx_i relaxed with sigma_x
%               (kappa states) - this is what keeps the wheel-spin mode
%               integrable at low speed; camber to ground = chassis
%               camber(travel) + sgn_i*phi (SAE per-wheel), clamped to the
%               tyre envelope, then converted to the MF inclination sign
%   tyres       MF 5.2 (tires/tireForces.m, fast path); Fy relaxes with
%               length sigma_y; above the envelope's top load the force
%               scales linearly with Fz (as the QSS peak-force model does)
%   sprung body heave: ms*zddot = sum F_body - ms*g - downforce
%               roll : Ixx*phiddot = -sum(y_i*F_body_i) - ms*ay*h' + ms*g*h'*phi
%               pitch: Iyy*thetaddot = -sum(xs_i*F_body_i) - Fx_s*hs - sum(xs_i*F_direct_i)
%                      + aero pitch moment - drag*hs
%   planar      m*(udot - v*r) = sum Fx_body - drag - rolling resistance
%               m*(vdot + u*r) = sum Fy_body ;  Izz*rdot = sum(x_i*Fy_i - y_i*Fx_i + Mz_i)
%   wheels      Iw*omegadot = T_drive - T_brake - Fx*R, with the engine
%               inertia reflected through the differential as a coupled
%               2 x 2 mass matrix on the driven axle (not while launching)
%   driveline   engine torque table (WOT / closed) at the wheel-speed rpm, clutch
%               slipping at the launch rpm in 1st gear, best-gear-at-speed with a
%               shift torque cut; ctrl(5) is an ignition-cut FRACTION (shift cut
%               and ECU traction / launch control, powertrain/control/)
%   diff        (8 Nov 2026) clutch-pack law dT_max = Tpre + S(ramp) |Tin|
%               (lsdParams.m, Gadola et al. 2021 eq 28-32): stuck while the
%               torque that holds both shafts at one speed fits (static mu),
%               else slipping with the capacity (dynamic mu) to the slower shaft
%   road        cosine bumps (car.transient.road) plus an optional ISO 8608
%               two-track random profile (car.transient.roadPSD, 36-state only)
%   UNITS       SI throughout (m, s, N, N m, rad); angles in out.* in deg
g = M.g;
psi = x(3); u = x(4); v = x(5); r = x(6);
z = x(7); phi = x(8); th = x(9); zd = x(10); phd = x(11); thd = x(12);
om = x(13:16).'; FyLag = x(17:20).'; kLag = x(21:24).'; Tt = x(25:28).';
delta = ctrl(1); thr = ctrl(2); brk = ctrl(3); gear = min(max(round(ctrl(4)), 1), M.nGears); cut = ctrl(5);
FxTotPrev = ctrl(6); hold = ctrl(7) > 0.5;
sg = M.sgn; xi = M.x; yi = M.y; xs = M.xs;
uP = max(u, 0.01);
mUax = M.mu(1) + M.mu(2); mUr = M.mu(3) + M.mu(4);        % unsprung mass per axle

% ---- suspension deflection and forces (up on the body) ----
% the frame twist (24 Oct 2026): each axle sees the body roll scaled by its
% rollFactor (front end rolls more than the rear when the rear is the stiffer
% end and the frame is finite; both 1 for a rigid frame) - see carDerive
rf = [M.rollFactorF M.rollFactorF M.rollFactorR M.rollFactorR];
w  = z - xs * th - yi .* rf * phi;
wd = zd - xs * thd - yi .* rf * phd;
uDof = M.unsprungDof > 0.5;
if uDof, zu = x(29:32).'; zud = x(33:36).'; else, zu = [0 0 0 0]; zud = [0 0 0 0]; end
trv = zu - w; vtrv = zud - wd;                              % suspension compression (unsprung up relative to the body corner)
trvMm = trv * 1000;
Fk = lut1m(M.trvGrid0, M.trvGridD, M.FkTab, trvMm);        % integral of the wheel rate
Fspring = max(M.Ws + Fk, 0);                                % a coil spring cannot pull
Fd = lut1m(M.vwGrid0, M.vwGridD, M.FdTab, vtrv);
phiF = (trv(1) - trv(2)) / M.tF;  phiR = (trv(3) - trv(4)) / M.tR;
Farb = [M.KarbF * phiF / M.tF, -M.KarbF * phiF / M.tF, M.KarbR * phiR / M.tR, -M.KarbR * phiR / M.tR];
lim  = [M.travelMax(1) M.travelMax(1) M.travelMax(3) M.travelMax(3)];
limD = [M.travelMax(2) M.travelMax(2) M.travelMax(4) M.travelMax(4)];
Fstop = M.bumpStopRate * (max(trv - lim, 0) - max(-trv - limD, 0));
Fsusp = Fspring + Fd + Farb + Fstop;

% ---- aero ----
q = 0.5 * M.rho * uP^2;
Fdown = q * M.CLA; Fdrag = q * M.CDA;
FdownF = Fdown * M.CoP; FdownR = Fdown - FdownF;

% ---- steer, camber, slips ----
toe = lut1m(M.trvGrid0, M.trvGridD, M.toeTab, trvMm) + [M.toeStatic(1) M.toeStatic(1) M.toeStatic(2) M.toeStatic(2)];
camCh = lut1m(M.trvGrid0, M.trvGridD, M.camTab, trvMm);
% elastokinematic compliance from the previous step's relaxed lateral force
% (positive OUTBOARD on each wheel, sg*Fy; the outside wheel of a turn sees
% an INBOARD force, so toePerFy > 0 toes the loaded wheel IN under load)
FyOut = sg .* FyLag;
toe = toe + M.compToeFy .* FyOut;
camCh = camCh + M.compCamFy .* FyOut;
ack = lut1m(M.ackGrid0, M.ackGridD, M.ackTab, [delta delta]);   % per-wheel Ackermann departure (transientBuildModel)
dRnv = 0; if isfield(M, 'nvRearSteerGain'), dRnv = max(min(M.nvRearSteerGain * delta, M.nvRearSteerMax), -M.nvRearSteerMax); end   % NOVEL: rear-wheel steer (FS 2027 T 2.8.11: <= 6 deg)
dlt = [delta + ack(1), delta + ack(2), dRnv, dRnv] + sg .* (toe * pi/180);
gam = camCh + sg .* rf * (phi * 180/pi);                   % camber to ground [deg], SAE per-wheel sign (axle roll = body roll x frame factor)
Vx0 = u - yi * r;  Vy0 = v + xi * r;
cd = cos(dlt); sd = sin(dlt);
Vx = Vx0 .* cd + Vy0 .* sd;
Vy = -Vx0 .* sd + Vy0 .* cd;
VxP = max(Vx, M.vMin);
alpha = atan2(-Vy, VxP);
kappaSS = (om * M.R - Vx) ./ VxP;

% ---- vertical loads: suspension + unsprung + lateral / longitudinal transfers ----
FyBodyF = FyLag(1) * cd(1) + FyLag(2) * cd(2);
FyBodyR = FyLag(3) + FyLag(4);
ayEst = (FyBodyF + FyBodyR) / M.m;                          % lateral acceleration implied by the tyre forces
hRC = lut1m(M.rollGrid0, M.rollGridD, M.hRCTab, [1 1] * abs(phi) * 180/pi);
hRCF = hRC(1); hRCR = hRC(2);
dFzLat = [-sg(1:2) * ((FyBodyF - mUax * ayEst) * hRCF + mUax * ayEst * M.zU) / M.tF, ...
          -sg(3:4) * ((FyBodyR - mUr  * ayEst) * hRCR + mUr  * ayEst * M.zU) / M.tR];
if hold, FxLT = 0; else, FxLT = FxTotPrev; end
FxS = FxLT * M.ms / M.m; FxU = FxLT - FxS;                 % sprung / unsprung shares of the longitudinal force
if FxLT < 0
    antiF = M.antiDive; antiR = M.antiLift;                 % braking: dive at the front, lift at the rear
else
    antiF = 0; antiR = M.antiSquat;                         % driving (rear wheel drive): only the rear links react
    if M.driveFront, antiF = M.antiSquat; end
end
dLong = FxS * M.hs / M.L; dLongU = FxU * M.zU / M.L;
dFzDirect = [-0.5 * (antiF * dLong + dLongU), -0.5 * (antiF * dLong + dLongU), 0.5 * (antiR * dLong + dLongU), 0.5 * (antiR * dLong + dLongU)];
FzLink = Fsusp + dFzLat + dFzDirect;                        % what the suspension (springs, dampers, bars, links) pushes down on the wheel with
if uDof
    % tyre: vertical spring + damper against the road under each wheel (cosine bumps at ground positions)
    Xw = x(1) + xi * cos(psi) - yi * sin(psi); Yw = x(2) + xi * sin(psi) + yi * cos(psi);
    Vgx = Vx0 * cos(psi) - Vy0 * sin(psi); Vgy = Vx0 * sin(psi) + Vy0 * cos(psi);
    zr = [0 0 0 0]; zrd = [0 0 0 0];
    for kb = 1:8
        if kb > M.roadN, break, end
        dxw = Xw - M.roadX(kb); dyw = Yw - M.roadY(kb); dd = sqrt(dxw.^2 + dyw.^2); on = dd < M.roadR(kb);
        zr = zr + on .* (0.5 * M.roadH(kb) * (1 + cos(pi * dd / M.roadR(kb))));
        dzdd = -0.5 * M.roadH(kb) * pi / M.roadR(kb) * sin(pi * dd / M.roadR(kb));
        zrd = zrd + on .* dzdd .* (dxw .* Vgx + dyw .* Vgy) ./ max(dd, 1e-6);
    end
    if M.roadPsdOn > 0.5
        % random two-track road (vd/road/roadProfilePSD.m): along-road coordinate xi, lateral eta (left +); the
        % wheel reads the left / right track profile, blended linearly across the track; periodic in roadLen
        cpr = cos(M.roadPsi); spr = sin(M.roadPsi);
        xiR = (Xw - M.roadX0) * cpr + (Yw - M.roadY0) * spr;
        etaR = -(Xw - M.roadX0) * spr + (Yw - M.roadY0) * cpr;
        xm = mod(xiR, M.roadLen);
        wl = min(max(0.5 + etaR / M.roadTrack, 0), 1);
        zr = zr + wl .* lut1(0, M.roadDx, M.roadZL, xm) + (1 - wl) .* lut1(0, M.roadDx, M.roadZR, xm);
        slope = wl .* lut1(0, M.roadDx, M.roadSL, xm) + (1 - wl) .* lut1(0, M.roadDx, M.roadSR, xm);
        zrd = zrd + slope .* (Vgx * cpr + Vgy * spr);
    end
    FzRaw = M.Wu + M.Ws + M.kt .* (zr - zu) + M.ct .* (zrd - zud);
    Fz = max(FzRaw, 0);
    lift = [0 0 0 0];
    Fbody = Fsusp;                                          % the body always feels its springs; a light wheel just droops
    zudd = (Fz - M.Wu - FzLink) ./ M.mu;
else
    FzRaw = M.Wu + FzLink;
    Fz = max(FzRaw, 0);
    lift = min(FzRaw, 0);                                   % < 0 on a lifted wheel: the body loses that much support
    zr = [0 0 0 0];                                         % (no road input on the rigid-unsprung model)
    Fbody = Fsusp + lift;                                   % force each corner applies to the sprung mass
    zudd = [0 0 0 0];
end

% ---- tyres (fast path: inline clamps to the validity envelope) ----
lim = M.tpLim;
FzT = min(Fz, lim(1));
sFz = Fz ./ max(FzT, 1);                                    % > 1 above the envelope: force scales with load (QSS convention)
aT = max(min(alpha * 180/pi, lim(2)), -lim(2));
kT = max(min(kLag, lim(3)), -lim(3));
% SAE per-wheel camber (negative = top inboard), clamped to the tyre's SAE
% envelope, then converted to the MF/ISO inclination (positive = top leans
% to the RIGHT of the tyre's heading): a left wheel with -1.5 deg SAE leans
% right (+1.5 ISO), a right wheel leans left (-1.5)
gS = max(min(gam, lim(5)), lim(4));
gT = -sg .* gS;
[Fx, Fy, Mz, tdiag] = tireForces(aT, kT, FzT, gT, M.tp, false);
% tyre temperature: grip multiplier (bell around the optimum, floor 0.6)
if M.thermalOn > 0.5
    gripT = max(1 - M.tyreKT * ((Tt - M.tyreTopt) / M.tyreTw).^2, 0.6);
else
    gripT = [1 1 1 1];
end
Fx = Fx .* sFz .* gripT; Fy = Fy .* sFz .* gripT; Mz = Mz .* sFz .* gripT;
% low-speed damping of the wheel-spin / relaxation mode (Pacejka's k_V,low
% term): a force proportional to the slip VELOCITY, faded out above 6 m/s
% where the relaxation itself damps the mode; sized for ~0.7 of critical
Kx = tdiag.Cx .* sFz;                                       % slip stiffness [N]
kV = 1.4 * sqrt(max(Kx, 1) * M.Iw(1) / M.sigmaX) / M.R;    % N per m/s of slip speed
blend = max(min((6 - VxP) / 3, 1), 0);
FxCap = tdiag.mux .* Fz .* gripT;                           % never more than the friction limit
Fx = max(min(Fx + blend .* kV .* (om * M.R - Vx), FxCap), -FxCap);
FyDot = (Fy - FyLag) .* VxP / M.sigmaY;
% longitudinal relaxation: the force builds over the distance the tread
% rolls, so the rate follows the faster of the contact-patch speed (|omega R|,
% a spinning wheel builds force quickly) and the road speed, floored at 1 m/s
kDot = (kappaSS - kLag) .* max(max(abs(om * M.R), VxP), 1) / M.sigmaX;
FxBody = Fx .* cd - FyLag .* sd;
FyBody = Fx .* sd + FyLag .* cd;

% ---- tyre thermal: slip power heats the tread, convection cools it ----
if M.thermalOn > 0.5
    Vsx = om * M.R - Vx; Vsy = -Vy;
    Pslip = abs(Fx .* Vsx) + abs(FyLag .* Vsy) + M.Crr * Fz .* VxP;
    Tdot = (Pslip - (M.tyreH0 + M.tyreH1 * uP) .* (Tt - M.tyreTamb)) / M.tyreC;
else
    Tdot = [0 0 0 0];
end

% ---- planar dynamics ----
Frr = M.Crr * sum(Fz);
FxTot = sum(FxBody) - Fdrag;
FxSum = FxTot - Frr;
FySum = sum(FyBody);
ud = v * r + FxSum / M.m;
vd = -u * r + FySum / M.m;
rd = (sum(xi .* FyBody) - sum(yi .* FxBody) + sum(Mz)) / M.Izz;
ay = vd + u * r;  ax = ud - v * r;

% ---- sprung-mass heave / roll / pitch ----
hRA = (hRCF * M.bs + hRCR * M.as) / M.L;                   % roll axis height under the sprung CG
hP = M.hs - hRA;
zdd = (sum(Fbody) - M.ms * g - Fdown) / M.ms;
phidd = (-sum(yi .* Fbody) - M.ms * ay * hP + M.ms * g * hP * phi) / M.Ixx;
Mpitch = -sum(xs .* Fbody) - sum(xs .* dFzDirect) - FxS * M.hs + FdownF * M.as - FdownR * M.bs - Fdrag * M.hs;
thdd = Mpitch / M.Iyy;
if isfield(M, 'nvInerterB') && uDof
    % NOVEL: parallel corner inerter, F_i = b_i (zu_dd_i - w_dd_i) (Smith 2002). Acceleration terms belong in the mass
    % matrix: [Mb + E'BG, -E'B; -BG, Mu + B] a = [Mb a0b; Mu a0u], a0 = the accelerations without the inerter.
    Bn = diag(M.nvInerterB); En = [1 1 1 1; -yi; -xs].'; Gn = [1 1 1 1; -yi .* rf; -xs].';
    Mbn = diag([M.ms M.Ixx M.Iyy]); Mun = diag(M.mu);
    an = [Mbn + En.' * Bn * Gn, -En.' * Bn; -Bn * Gn, Mun + Bn] \ [Mbn * [zdd; phidd; thdd]; Mun * zudd(:)];
    zdd = an(1); phidd = an(2); thdd = an(3); zudd = an(4:7).';
end

% ---- driveline ----
Tdrive = [0 0 0 0];
rpm = M.idleRpm; Te = 0;
if M.driveRear, omAx = 0.5 * (om(3) + om(4)); i1 = 3; i2 = 4; else, omAx = 0.5 * (om(1) + om(2)); i1 = 1; i2 = 2; end
ratio = M.ratio(gear);
rpmWheel = max(omAx, 0) * ratio * 60 / (2*pi);
launching = (gear == 1) && rpmWheel < M.launchRpm;
if launching, rpm = M.launchRpm; else, rpm = max(min(rpmWheel, M.redline + 400), M.idleRpm); end
Twot = lut1(M.rpmGrid0, M.rpmGridD, M.Twot, rpm);
Tcl  = lut1(M.rpmGrid0, M.rpmGridD, M.Tclosed, rpm);
if launching, Tcl = 0; end
% ignition cut fraction cut in [0, 1] (gear-shift cut and the ECU's traction / launch control, max of the requests)
Te = (thr * Twot + (1 - thr) * Tcl) * (1 - cut);
if M.cutFriction > 0.5, Te = Te + cut * Tcl; end                 % cut cylinders still pump and rub
if hold, Te = 0; end
Tax = Te * ratio * M.eta;                                         % carrier input torque
Tbr = brk * M.TbrakeMax .* tanh(om / 0.2);
% ---- differential: clutch-pack locking law (lsdParams.m; Gadola et al. 2021 eq 28-32, Guiggiani eq 3.127) ----
% The shafts get Tax/2 -/+ Tc; Tc is the torque the clutch packs move from wheel i1 to wheel i2. Locked (stuck)
% while the torque that keeps the two shafts at one speed fits inside the capacity: Tc_stop removes any residual
% speed difference over the horizon M.lsdHorizon (an algebraic stick force, not a stiff regularisation); slipping
% otherwise, with |2 Tc| = the capacity and the torque going to the slower shaft.
dOm = om(i1) - om(i2);
rampD = M.lsdSd * max(Tax, 0) + M.lsdSc * max(-Tax, 0);
rampS = M.lsdSdS * max(Tax, 0) + M.lsdScS * max(-Tax, 0);
if M.lsdPreMax > 0.5
    capD = max(M.lsdTpre, rampD); capS = max(M.lsdTpreS, rampS);
else
    capD = M.lsdTpre + rampD; capS = M.lsdTpreS + rampS;
end
cap = capD + (capS - capD) * max(1 - abs(dOm) / M.lsdOmStick, 0);   % static coefficient near zero slip
Q = Tbr + Fx * M.R;                                               % torques the brakes and the road take off each wheel
I1 = M.Iw(i1); I2 = M.Iw(i2);
Tstop = ((0.5 * Tax - Q(i1)) / I1 - (0.5 * Tax - Q(i2)) / I2 + dOm / M.lsdHorizon) / (1 / I1 + 1 / I2);
Tc = min(max(Tstop, -0.5 * cap), 0.5 * cap);                      % cap bounds the DIFFERENCE 2 Tc
Tdrive(i1) = 0.5 * Tax - Tc; Tdrive(i2) = 0.5 * Tax + Tc;
Ttot = Tdrive - Tbr - Fx * M.R;
omd = Ttot ./ M.Iw;
% engine inertia through the differential: the two driven wheels share the
% reflected crank inertia as a coupled pair (common mode sees Ie*G^2, the
% left-right difference sees none); the clutch slips while launching
if ~launching && M.Ie > 0
    c = 0.25 * M.Ie * ratio^2;
    A = [M.Iw(i1) + c, c; c, M.Iw(i2) + c];
    sol = A \ [Ttot(i1); Ttot(i2)];
    omd(i1) = sol(1); omd(i2) = sol(2);
end

% ---- assemble ----
xdot = zeros(M.nStates, 1);
xdot(1) = u * cos(psi) - v * sin(psi);
xdot(2) = u * sin(psi) + v * cos(psi);
xdot(3) = r;
xdot(4) = ud; xdot(5) = vd; xdot(6) = rd;
xdot(7) = zd; xdot(8) = phd; xdot(9) = thd;
xdot(10) = zdd; xdot(11) = phidd; xdot(12) = thdd;
xdot(13:16) = omd.';
xdot(17:20) = FyDot.';
xdot(21:24) = kDot.';
xdot(25:28) = Tdot.';
if uDof, xdot(29:32) = zud.'; xdot(33:36) = zudot2col(zudd); end
if nargout > 1
    out = struct('Fz', Fz, 'Fx', Fx, 'Fy', FyLag, 'FySS', Fy, 'Mz', Mz, 'alpha_deg', alpha * 180/pi, 'kappa', kLag, ...
        'kappaSS', kappaSS, 'camber_deg', gam, 'toe_deg', toe, 'delta_deg', dlt * 180/pi, 'travel_mm', trvMm, 'Fsusp', Fsusp, ...
        'lift', lift, 'ax', ax, 'ay', ay, 'rpm', rpm, 'Te', Te, 'Tdrive', Tdrive, 'Tbrake', Tbr, 'Fdown', Fdown, 'Fdrag', Fdrag, ...
        'hRC', [hRCF hRCR], 'muy', tdiag.muy, 'mux', tdiag.mux, 'beta_deg', atan2(v, uP) * 180/pi, 'V', hypot(u, v), 'FxTot', FxTot, ...
        'ud', ud, 'vd', vd, 'rd', rd, 'zdd', zdd, 'phidd', phidd, 'thdd', thdd, 'tyreT_C', Tt, 'gripT', gripT, 'zu', zu, 'FzLink', FzLink, ...
        'zr', zr, 'TlsdTransfer', Tc, 'cut', cut);
end
end

function c = zudot2col(v)
c = v(:);
end
