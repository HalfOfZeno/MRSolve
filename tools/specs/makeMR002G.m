function [file, R] = makeMR002G(write)
%MAKEMR002G Generate car/specs/MR002G.m: MR002F + the first Step 5 corrections (15 Nov 2026, decided by the user).
%   [file, R] = makeMR002G()          writes the spec;  makeMR002G(false) only returns the changed leaves
% Every correction is a ledger entry (docs/refactor/DEVIATION_LEDGER.md); its score delta is measured one at a time.
% The flat-aero-map fix (L-S5-flatMap) is a CODE fix (aero/aeroMap.m), not a spec change, so it is not listed here.
if nargin < 1, write = true; end
child = struct('id', 'MR002G', 'status', 'main', ...
    'reason', 'Step 5 corrections: CFD-to-track downforce factor, frame torsion from the MR002F wireframe FE, built-up unsprung mass, driver skill, tyre grip distribution', ...
    'note', ['Decisions: user, 15 Nov 2026 (chat). Parent MR002F stays frozen as the legacy reference (368.2661 FS pts).' newline ...
             'Not yet corrected (queued in the ledger): rear upper leg below the half-shaft, gearbox, POSTX.']);
C = {
    'L-S5-cfdFactor', @cfdFactor,  'aero.cfdFactor 0.80 (truncated normal mean 0.80 sd 0.10 on [0.60 1.00]) on downforce; CdA raw'
    'L-S5-torsion',   @torsion,    'chassis torsion 2302 (MR002E beam model) -> 749 N m/deg (team beam FE on the MR002F wireframe, frame between pickup sets)'
    'L-S5-unsprung',  @unsprung,   'built-up unsprung model (mass/unsprungModel) per corner; rear CV + half-shaft outboard halves moved out of the sprung half-shaft row'
    'L-S5-driver',    @driver,     'driver skill 1.00 -> 0.95 of the G-G-V envelope (first-year team; truncnormal sd 0.025 on the band 0.90-1.00)'
    'L-S5-tyreGrip',  @tyreGrip,   'tyre grip distribution as car data: muY x prior truncnormal 1.00 sd 0.06 on [0.85 1.08] (no TTC data); HELD at nominal (active false) until TTC'
    };
[file, R] = writeChildSpec('MR002F', child, C, struct('write', write));
end

function c = cfdFactor(c)
% Evidence (Research/FS_aero_ranges_and_novel_concepts.md): full packages with an undertray read 9-35 % below CFD -
% TU Wien undertray taps 0.91 (17 runs, Kirchberger 2023), UNI Maribor load cells 0.78 at 50 km/h (Dewesoft 2024),
% Monash 2003 0.65 (Wordley & Saunders 2006, older method); isolated wings match within 1-7 % (Race UP, Milan 2018),
% so the factor does not exceed ~1. Most likely value 0.80 (the research's central value, next to Maribor's 0.78);
% sd 0.10 spans the modern points; truncated at 0.60 / 1.00. CdA: no published correlation error -> raw CFD value
% (+-15 % numerical band for robustness runs), which is also the conservative side for drag and fuel.
c.aero.cfdFactor = 0.80;
c.aero.cfdFactorUncertainty = struct('dist', 'truncnormal', 'mean', 0.80, 'sd', 0.10, 'lo', 0.60, 'hi', 1.00, ...
    'CdA_band', 0.15, 'source', 'Research/FS_aero_ranges_and_novel_concepts.md: TU Wien 0.91, Maribor 0.78, Monash 0.65; wings 0.93-1.0');
end

function c = torsion(c)
% team 3-D beam FE (MR002F_tools_bundle fe/torsion.py) on reports/MR002F/CAD/MR002F_tabs_team.csv (md5 ce241672...):
% K_chassis 749.5 N m/deg (front vs rear pickup-set twist), K_wheel 299.8 (wheel to wheel, incl. arms / links / tabs).
% Rigid welded joints: the real frame is softer (tabs, joint flex) - measure on the jig.
c.chassis.torsionalStiffness_NmPerDeg = 749;
end

function c = unsprung(c)
[c, U] = applyUnsprungModel(c); %#ok<ASGLU>
C = c.mass.components;
i = find(strcmp({C.name}, 'Half shafts'), 1);
if isempty(i), error('makeMR002G:halfShafts', 'No ''Half shafts'' component row.'); end
C(i).mass_kg = C(i).mass_kg - 2 * 1.2;     % unsprungModel puts 1.2 kg per rear corner (CV + shaft outboard half) unsprung
C(i).name = 'Half shafts (inboard halves; outboard halves in the wheel assemblies)';
c.mass.components = C;
if isfield(c.mass, 'fromComponents'), c.mass = rmfield(c.mass, 'fromComponents'); end
c = carRederiveTotals(c);
end

function c = tyreGrip(c)
% No TTC data for the Hoosier 20.0x7.5-13 R35B: the grip level is the largest single uncertainty (Monte Carlo 15 Nov:
% ~75-80 % of the score variance, ~9 pts per 1 % of grip). Box = tires/tirePhysicalBox.m muY [0.85 1.08] x prior
% (JUDGEMENT: asphalt vs belt, temperature, pressure, batch); the prior is the most likely value; sd 0.06 puts the
% lower edge at -2.5 sd and the upper at +1.3 sd - the heavier tail is the downside. Decision: user, 15 Nov 2026.
% Read by stageMonteCarlo as a 'tirePhysical' factor (scale muY, refit the MF set); the force model never sees it
% (transientBuildModel>forceModelTire strips *Uncertainty fields). Replace with TTC / on-car data when available.
% HELD AT NOMINAL (active = false; user, 15 Nov 2026): TTC data arrive within the week, so the grip spread is not
% sampled meanwhile - it would dominate every robustness result (~75-80 % of the variance) and hide the rest of MRSolve.
% Set active = true (and re-centre / shrink from the TTC fit) to sample it; stageMonteCarlo has the GP surrogate ready.
c.tires.gripUncertainty = struct('dist', 'truncnormal', 'quantity', 'muY', 'mean', 1, 'sd', 0.06, 'lo', 0.85, 'hi', 1.08, ...
    'active', false, 'heldReason', 'held at nominal until the TTC data arrive (user, 15 Nov 2026)', ...
    'source', 'tires/tirePhysicalBox.m muY box x prior (JUDGEMENT, no TTC data); decision 15 Nov 2026: prior = most likely, sd 0.06');
end

function c = driver(c)
% A first-year team's drivers reach ~95 % of the car's envelope (decision 15 Nov 2026). The band 0.90 - 1.00 is the
% spread between a weak and a perfect lap; sd 0.025 puts that band at +-2 sigma. stageMonteCarlo samples it.
c.driver.skill = 0.95;
c.driver.skillUncertainty = struct('dist', 'truncnormal', 'mean', 0.95, 'sd', 0.025, 'lo', 0.90, 'hi', 1.00, ...
    'source', 'decision 15 Nov 2026 (chat): skill 0.95, robustness band 0.90-1.00 taken as +-2 sigma');
end
