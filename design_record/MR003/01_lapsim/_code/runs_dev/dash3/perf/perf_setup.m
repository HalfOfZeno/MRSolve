% perf_setup.m (22 Nov 2026, SHADOW runs/_dev/dash3/perf) - lead items 2-4 on car (d2): baseline setup sheet (springs, wheel rates with the issued
% F05C / RR5 motion ratios, ARB as optimised by the scorer, ride heights, camber / toe, tyre pressure [A], TTX25 C12/R12 clicker baseline for a damping
% ratio target), endurance fuel (suite fuelModelSI on the scorer's endurance laps) + D 9.4 efficiency vs EFmin, event setups from perf_sweeps.m.
% Writes perf/setup_sheet.csv, dampers.csv, fuel.csv, efficiency_vs_EFmin.csv, event_setups.csv, shift_points.csv, MR003_setup_baseline_r0.md + 4 figures.
R0 = 'C:\Users\yoges\Documents\FSAE_SimSuite'; cd(R0); DD = fullfile(R0, 'runs', '_dev', 'dash3'); PD = fullfile(DD, 'perf'); FD = fullfile(DD, 'deck_figs'); RD = fullfile(R0, 'runs', '_dev', 'mhb', 'rad');
addpath(fullfile(R0, 'runs', '_dev', 'body', 'work', 'helpers'), '-begin'); addpath(fullfile(R0, 'runs', '_dev', 'aero2'), '-begin'); addpath(fullfile(DD, 'shadow')); rehash;
set(groot, 'defaultAxesFontSize', 15, 'defaultTextFontSize', 13, 'defaultLineLineWidth', 2.2, 'defaultAxesXGrid', 'on', 'defaultAxesYGrid', 'on', 'defaultAxesBox', 'on');
L2 = load(fullfile(RD, 'mass_r6p3e_r3_d2.mat')); c0 = L2.cM; S0 = L2.SM; D = load(fullfile(DD, 'd2data.mat')); SW = load(fullfile(PD, 'sweeps.mat'));
Cc = load(fullfile(R0, 'data', 'scoring', 'FS2027_ctx_v2c.mat')); fc = fieldnames(Cc); ctx = Cc.(fc{1}); md = {}; say = @(varargin) fprintf(varargin{:});
%% 1. masses, rates, frequencies
m = c0.mass.components; M = [m.mass_kg]; WB = 1000 * c0.geometry.wheelbase_m; xg = sum(M .* [m.x_mm]) / sum(M); zg = sum(M .* [m.z_mm]) / sum(M); fF = 1 - xg / WB;
us = false(size(M)); if isfield(m, 'sprung'), us = ~[m.sprung]; end; mU = sum(M(us)); if mU == 0, mU = 4 * c0.mass.unsprungPerCorner_kg; end
mUF = mU / 4; mUR = mU / 4; mT = sum(M); msF = (mT * fF - 2 * mUF) / 2; msR = (mT * (1 - fF) - 2 * mUR) / 2;
[~, iF] = min(abs(D.K.F.wheelTravel_mm)); [~, iR] = min(abs(D.K.R.wheelTravel_mm)); MRF = D.K.F.MR(iF); MRR = D.K.R.MR(iR);
kF = c0.setup.springRateFront_Npmm; kR = c0.setup.springRateRear_Npmm; kwF = kF * MRF ^ 2; kwR = kR * MRR ^ 2; kt = c0.tires.verticalRate_Npmm;
krF = kwF * kt / (kwF + kt); krR = kwR * kt / (kwR + kt); fnF = sqrt(krF * 1e3 / msF) / 2 / pi; fnR = sqrt(krR * 1e3 / msR) / 2 / pi;
tF = 1000 * c0.geometry.trackFront_m; tR = 1000 * c0.geometry.trackRear_m; KphiF = kwF * 1e3 * (tF / 1000) ^ 2 / 2 * pi / 180; KphiR = kwR * 1e3 * (tR / 1000) ^ 2 / 2 * pi / 180;
say('mass %.1f kg, front %.3f, CG z %.0f | unsprung %.1f kg | sprung corner F %.1f R %.1f kg\n', mT, fF, zg, mU, msF, msR);
say('MR (wheel -> damper) F05C %.3f RR5 %.3f | springs %.1f / %.1f N/mm (%.0f / %.0f lb/in) | wheel rates %.1f / %.1f N/mm | ride (with tyre %.0f N/mm) %.1f / %.1f N/mm | f %.2f / %.2f Hz\n', ...
    MRF, MRR, kF, kR, kF / 0.175127, kR / 0.175127, kwF, kwR, kt, krF, krR, fnF, fnR);
%% 2. dampers (C12/R12)
T = readtable(fullfile(PD, 'ttx25_C12R12_digitised.csv'), 'CommentStyle', '#', 'TextType', 'string'); v = [25 50 100 150 200 250];
zLS = 0.675; zHS = 0.35; % [S: lead brief 22 Nov, FSAE damper practice: low-speed zeta 0.65-0.70 (body control), high-speed 0.3-0.4 (bump / kerb compliance)]
ax = {'front', msF, krF, MRF; 'rear', msR, krR, MRR}; DR = table(); 
for a = 1:2
    ms = ax{a, 2}; kw = ax{a, 3} * 1e3; mr = ax{a, 4}; ccr = 2 * sqrt(kw * ms);                    % wheel-referred critical damping N s/m
    cLSt = zLS * ccr / mr ^ 2 / 1000; cHSt = zHS * ccr / mr ^ 2 / 1000;                          % damper-referred targets N/(mm/s)
    for br = ["pos", "neg"]
        L = T(T.sweep == "LS" & T.branch == br, :); H = T(T.sweep == "HS" & T.branch == br, :);
        cLS = L.F25 / 25; clk = L.setting; nLS = interp1(flipud(cLS), flipud(clk), cLSt, 'linear', 'extrap'); nLS = min(max(nLS, 0), 25);
        FL = @(n, col) interp1(clk, L.(col), n); F0 = @(col) L.(col)(clk == 0); FH = @(t, col) interp1(H.setting, H.(col), t);
        hs = linspace(0, 4.3, 44); cH = arrayfun(@(t) ((FL(nLS, 'F200') - (F0('F200') - FH(t, 'F200'))) - (FL(nLS, 'F100') - (F0('F100') - FH(t, 'F100')))) / 100, hs);
        [~, j] = min(abs(cH - cHSt)); tHS = hs(j);
        zA = cLS(1) * 0; zLSa = interp1(clk, cLS, round(nLS)) * mr ^ 2 * 1000 / ccr; zHSa = cH(j) * mr ^ 2 * 1000 / ccr;
        DR = [DR; table(string(ax{a, 1}), br, ms, kw / 1e3, mr, ccr, cLSt, cHSt, nLS, round(nLS), zLSa, tHS, round(tHS * 2) / 2, zHSa, ...
            'VariableNames', {'axle', 'branch', 'm_sprung_corner_kg', 'ride_rate_Npmm', 'MR', 'c_crit_wheel_Nspm', 'cLS_target_Nmmps', 'cHS_target_Nmmps', 'LS_clicks_exact', 'LS_clicks', 'zeta_LS_at_click', 'HS_turns_exact', 'HS_turns', 'zeta_HS_at_setting'})]; %#ok<AGROW>
    end
end
writetable(DR, fullfile(PD, 'dampers.csv')); disp(DR);
%% 3. shift points (scorer laps of (d2), d2data)
SP = table(); ev = D.ev;
for j = 1:numel(ev)
    g = ev(j).T.gear; r = ev(j).T.rpm; k = find(diff(g) > 0); if isempty(k), continue, end
    for q = 1:numel(k), SP = [SP; table(string(ev(j).event), string(ev(j).slug), g(k(q)), g(k(q) + 1), r(k(q)), r(k(q) + 1), 'VariableNames', {'event', 'course', 'from', 'to', 'rpm_before', 'rpm_after'})]; end %#ok<AGROW>
end
writetable(SP, fullfile(PD, 'shift_points.csv'));
SPs = groupsummary(SP, {'event', 'from'}, {'mean', 'min', 'max'}, 'rpm_before'); writetable(SPs, fullfile(PD, 'shift_points_summary.csv')); disp(SPs);
%% 4. fuel (fuelModelSI on the scorer's endurance laps of (d2)) + efficiency D 9.4 vs EFmin
LT = fsLapTraces(c0, ctx, S0); c = fsApplyScoringConventions(c0, ctx.scoringCar); c.setup.arbFront_NmPerDeg = S0.bars(1); c.setup.arbRear_NmPerDeg = S0.bars(2); c.sim.ayScale = S0.ayScale;
[veh_, ~, c] = fsQssVehicle(c); ce = S0.courses.endurance; FU = table();
for k = 1:numel(LT.endurance)
    Fq = fuelModelSI(LT.endurance{k}, veh_); nL = round(22000 / Fq.lap_m);
    FU = [FU; table(string(ce.slug{k}), ce.weight(k), Fq.lap_m, LT.endurance{k}.lap_time, Fq.fuel_kg, nL, Fq.fuel_kg * nL, LT.endurance{k}.lap_time * nL, 'VariableNames', ...
        {'course', 'weight', 'lap_m', 'lap_s', 'fuel_per_lap_kg', 'laps_22km', 'fuel_22km_kg', 'time_22km_s'})]; %#ok<AGROW>
end
rhoF = 0.745; try, rhoF = c0.powertrain.engine.gasoline_density_kg_per_L; catch, try, rhoF = c0.powertrain.engine.gasoline_density; catch, end, end
FU.fuel_22km_L = FU.fuel_22km_kg / rhoF; w = FU.weight / sum(FU.weight); fuelKg = sum(w .* FU.fuel_22km_kg); fuelL = fuelKg / rhoF; Ttot = sum(w .* FU.time_22km_s);
writetable(FU, fullfile(PD, 'fuel.csv')); disp(FU);
say('endurance fuel (weighted courses): %.2f kg = %.2f L at %.3f kg/L [fuelModelSI, UNCALIBRATED; BSFC field %g g/kWh] | race time %.0f s\n', fuelKg, fuelL, rhoF, c0.powertrain.engine.BSFC_g_per_kWh, Ttot);
EF = Ttot ^ 2 * fuelKg; r_ = [0.5 0.6 0.7 0.8 0.9 1.0]'; EFmin = EF * r_; pts = 100 * ((2 * EFmin - min(EF, 2 * EFmin)) ./ (2 * EFmin - EFmin)) .^ 2;
EE = table(r_, EFmin, repmat(EF, numel(r_), 1), pts, 'VariableNames', {'EFmin_over_EFteam', 'EFmin_s2kg', 'EF_team_s2kg', 'efficiency_points_of_100'}); writetable(EE, fullfile(PD, 'efficiency_vs_EFmin.csv')); disp(EE);
%% 5. event setups (perf_sweeps rows; gear and wing effects taken as independent [A])
GT = SW.GT; WT = SW.WT; b = find(GT.x == c0.powertrain.driveline.final_drive, 1); bw = 1; evN = {'accel', 'skid', 'AX', 'EN'}; ES = table();
for e = 1:4
    tg = GT.(['t_' evN{e}]); tw = WT.(['t_' evN{e}]); [~, ig] = min(tg); [~, iw] = min(tw);
    dT = (tg(ig) - tg(b)) + (tw(iw) - tw(bw)); dP = (GT.(['pu_' evN{e}])(ig) - GT.(['pu_' evN{e}])(b)) + (WT.(['pu_' evN{e}])(iw) - WT.(['pu_' evN{e}])(bw));
    ES = [ES; table(string(evN{e}), GT.case(ig), WT.case(iw), tg(b), tg(b) + dT, dT, dP, GT.arbF(ig), GT.arbR(ig), 'VariableNames', {'event', 'final_drive', 'wing_holes', 't_base_s', 't_setup_s', 'dt_s', 'd_uncapped_pts', 'arbF_Nmdeg', 'arbR_Nmdeg'})]; %#ok<AGROW>
end
[~, ib] = max(GT.uncapped); [~, ibc] = max(GT.capped); writetable(ES, fullfile(PD, 'event_setups.csv')); disp(ES);
say('best single final drive: uncapped %s (%.3f), capped %s (%.3f) | base %s %.3f / %.3f\n', GT.case(ib), GT.uncapped(ib), GT.case(ibc), GT.capped(ibc), GT.case(b), GT.uncapped(b), GT.capped(b));
%% 6. setup sheet CSV + md
br = S0.bars; SS = {'Springs front / rear', sprintf('%.1f / %.1f N/mm (%.0f / %.0f lb/in)', kF, kR, kF / 0.175127, kR / 0.175127), '[S] car (d2): front x1.5 package (375 lb/in), rear 250 lb/in';
 'Motion ratio (damper/wheel) at ride', sprintf('%.3f F05C / %.3f RR5', MRF, MRR), '[C] kinematics d2data.m (issued points)';
 'Wheel rate front / rear', sprintf('%.1f / %.1f N/mm', kwF, kwR), '[C] k x MR^2';
 'Ride frequency front / rear', sprintf('%.2f / %.2f Hz (tyre %.0f N/mm in series)', fnF, fnR, kt), '[C] sprung corner mass from the (d2) mass table';
 'Spring roll stiffness front / rear', sprintf('%.0f / %.0f N m/deg', KphiF, KphiR), '[C] k_w t^2 / 2';
 'ARB (scorer optimum) front / rear', sprintf('%.0f / %.0f N m/deg (box F 0-%d, R 0-%d)', br(1), br(2), S0.barBox(1, 2), S0.barBox(2, 2)), '[C] fsScoreCar bar search on (d2); bar hardware to size';
 'Ride height', 'front +10 mm over the map reference (floor front true static 45.0 mm, FW r4 low point 80.4 mm); rear at reference (floor rear 45.0 mm); packers at 25 mm wheel travel, all four corners', '[S] lead decisions 21 Nov; d2score clearance table';
 'Static camber front / rear', sprintf('%.2f / %.2f deg', c0.setup.staticCamberFront_deg, c0.setup.staticCamberRear_deg), '[S] car (d2) setup';
 'Static toe front / rear', sprintf('%.2f / %.2f deg', c0.setup.staticToeFront_deg, c0.setup.staticToeRear_deg), '[S] car (d2) setup';
 'Brake bias front', sprintf('%.1f %% (model); hardware bias hard stop 69 %%', 100 * c0.setup.brakeBiasFront), '[S] car / systems r3';
 'Tyre pressure (hot)', '12 psi hot target, tune 10-14 psi on tyre temperatures', '[A] FSAE practice; TTC rounds test FSAE tyres at 8-14 psi. Not modelled in the lap sim';
 'Dampers C12/R12 (LS clicks from closed / HS turns from open)', sprintf('front LS %d / HS %.1f, rear LS %d / HS %.1f (pos-branch basis)', DR.LS_clicks(1), DR.HS_turns(1), DR.LS_clicks(3), DR.HS_turns(3)), ...
    sprintf('[C] zeta LS %.3f / HS %.2f target; dyno curves digitised +-15 %%', zLS, zHS);
 'Final drive', sprintf('13/%d (%.3f); best single ratio uncapped %s, capped %s', c0.powertrain.driveline.rearSprocketTeeth, c0.powertrain.driveline.final_drive, GT.case(ib), GT.case(ibc)), '[C] perf_sweeps.m';
 'Wing holes', 'FW r4 L (28 deg) / RW r3 M (lead pick 22 Nov)', '[S]';
 'Endurance fuel', sprintf('%.2f kg = %.2f L per 22 km (uncalibrated fuelModelSI)', fuelKg, fuelL), '[C]'};
writecell([{'item', 'value', 'source'}; SS], fullfile(PD, 'setup_sheet.csv'));
md{end + 1} = '# MR003 baseline setup sheet r0 (car (d2), 22 Nov 2026)'; md{end + 1} = ''; md{end + 1} = '| Item | Value | Source |'; md{end + 1} = '|---|---|---|';
for k = 1:size(SS, 1), md{end + 1} = sprintf('| %s | %s | %s |', SS{k, :}); end %#ok<AGROW>
md{end + 1} = ''; md{end + 1} = '## Event setups (from the final-drive and wing-hole sweeps; effects assumed additive [A])'; md{end + 1} = '| Event | Final drive | Wing holes | base s | setup s | dt s | d uncapped pts |'; md{end + 1} = '|---|---|---|---|---|---|---|';
for k = 1:height(ES), md{end + 1} = sprintf('| %s | %s | %s | %.3f | %.3f | %+.3f | %+.2f |', ES.event(k), ES.final_drive(k), ES.wing_holes(k), ES.t_base_s(k), ES.t_setup_s(k), ES.dt_s(k), ES.d_uncapped_pts(k)); end %#ok<AGROW>
md{end + 1} = ''; md{end + 1} = 'Notes: QSS lap sim (no damping, no tyre-pressure or temperature effect); dampers are a starting point for the shaker / track; the fuel model is uncalibrated until MaxxECU logs exist; efficiency points depend on EFmin (not supplied: see efficiency_vs_EFmin.csv).';
writelines(string(md), fullfile(PD, 'MR003_setup_baseline_r0.md'));
%% 7. figures
f = nf(); tiledlayout(1, 2, 'TileSpacing', 'compact'); nexttile; dP = [GT.pu_accel GT.pu_skid GT.pu_AX GT.pu_EN] - [GT.pu_accel(b) GT.pu_skid(b) GT.pu_AX(b) GT.pu_EN(b)];
plot(GT.x, dP, '-o'); hold on; plot(GT.x, GT.uncapped - GT.uncapped(b), 'k-s', 'LineWidth', 3); xline(GT.x(b), ':', 'base 13/52');
xlabel('Final drive ratio (13 T front)'); ylabel('\Delta uncapped points vs base'); legend('accel', 'skidpad', 'autocross', 'endurance', 'total', 'Location', 'best'); title('Final-drive sweep (PC37 box, primary 2.111)');
nexttile; Sg = SPs(SPs.event == "autocross" | SPs.event == "endurance" | SPs.event == "accel", :); gb = categorical(Sg.event + " " + string(Sg.from) + "-" + string(Sg.from + 1));
barh(gb, Sg.mean_rpm_before); xlabel('Mean rpm at upshift'); title('Shift points in the lap sims (d2)'); xline(c0.powertrain.engine.redline_rpm, '--', 'redline');
writetable(GT, fullfile(FD, 'F10_gearing.csv')); sv(f, FD, 'F10_gearing');
f = nf(); cats = categorical(WT.case, WT.case); bar(cats, [WT.t_accel - WT.t_accel(1), WT.t_skid - WT.t_skid(1), WT.t_AX - WT.t_AX(1), WT.t_EN - WT.t_EN(1)]); ylabel('\Delta event time vs FW L / RW M (s)');
legend('accel', 'skidpad', 'autocross', 'endurance lap', 'Location', 'best'); title('Wing-hole matrix on car (d2): FW r4 L/M/H x RW r3 M/H'); writetable(WT, fullfile(FD, 'F11_wing_holes.csv')); sv(f, FD, 'F11_wing_holes');
f = nf(); tiledlayout(1, 2, 'TileSpacing', 'compact'); L = T(T.sweep == "LS" & T.branch == "pos", :);
for a = 1:2
    nexttile; for q = 1:height(L), plot([0 v], [0 L{q, 4:9}], '-', 'Color', [0.6 0.6 0.6], 'LineWidth', 1.2); hold on; text(250, L.F250(q), sprintf(' %d', L.setting(q)), 'FontSize', 10); end
    r = DR(DR.axle == string(ax{a, 1}) & DR.branch == "pos", :); vv = 0:5:250; plot(vv, r.cLS_target_Nmmps * min(vv, 25) + r.cHS_target_Nmmps * max(vv - 25, 0), 'r-', 'LineWidth', 3);
    xlabel('Damper velocity (mm/s)'); ylabel('Force (N)'); title(sprintf('%s: target \\zeta %.2f LS / %.2f HS -> LS %d clicks, HS %.1f turns', ax{a, 1}, zLS, zHS, r.LS_clicks, r.HS_turns));
end
sgtitle('Ohlins TTX25 MkII C12/R12 low-speed sweep (digitised) against the damping target', 'FontSize', 17, 'FontWeight', 'bold'); writetable(DR, fullfile(FD, 'F12_dampers.csv')); sv(f, FD, 'F12_dampers');
f = nf(); tiledlayout(1, 2, 'TileSpacing', 'compact'); nexttile; bar(categorical(FU.course), FU.fuel_22km_L); ylabel('Fuel per 22 km (L)'); title(sprintf('Endurance fuel, weighted %.2f L (uncalibrated)', fuelL));
yline(4.7, '--', 'rev C usable target 4.7 L'); nexttile; plot(EE.EFmin_over_EFteam, EE.efficiency_points_of_100, '-o'); xlabel('EF_{min} / EF_{MR003}'); ylabel('Efficiency points (of 100)'); title('D 9.4 efficiency vs the unknown field best');
writetable(FU, fullfile(FD, 'F13_fuel.csv')); writetable(EE, fullfile(FD, 'F13_efficiency.csv')); sv(f, FD, 'F13_fuel_efficiency');
disp('perf_setup DONE');
function f = nf(), f = figure('Visible', 'off', 'Color', 'w', 'Units', 'inches', 'Position', [0 0 10.667 6]); end
function sv(f, FD, nm), exportgraphics(f, fullfile(FD, [nm '.png']), 'Resolution', 150, 'BackgroundColor', 'white'); close(f); end
