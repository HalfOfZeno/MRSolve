function varargout = mr001Ledger(action, varargin)
%MR001LEDGER The MR001 confirmation ledger: one row per input parameter,
% with whether the team has confirmed it, from what source, and when.
%
%   L = mr001Ledger()                 load the ledger (create it from
%                                     carRegistry + the MR001-only rows the
%                                     first time) - a table
%   L = mr001Ledger('reset')          rebuild it from scratch (everything
%                                     back to UNCONFIRMED; old file kept as
%                                     ledger_<timestamp>.json)
%   mr001Ledger('save', L)            write it back
%   L = mr001Ledger('add', group, path, label, units, note)
%                                     add an input row the ledger did not
%                                     have (status unconfirmed), kept in
%                                     walk order; no-op if the path exists
%   [car, L] = mr001Ledger('apply', car)   put every confirmed / candidate
%                                     value onto the car struct
%   f = mr001Ledger('file')           its path: reports/MR001/ledger.json
%                                     (or the MR001_LEDGER environment
%                                     variable, which the tests set)
%
% Row status:
%   unconfirmed  the suite's default is in the car; nobody has checked it
%   candidate    a researched / vendor value is in the car, pending the
%                team's confirmation (mr001Candidate)
%   confirmed    the team confirmed it (mr001Confirm) - source + date kept
%   output       not an input: the suite DESIGNS it (hardpoints, aero
%                targets, spring / bar rates, final drive, ...)
%
% Why a ledger and not tags in the code: the registry tag (REAL /
% PLACEHOLDER / ...) says where a number came from; the ledger says whether
% THIS iteration's team has looked at it, which is a different question and
% a dated one. It lives next to the MR001 results, in JSON, so it survives
% code changes and can be diffed / reviewed like any other design record.

if nargin < 1 || isempty(action), action = 'load'; end
f = ledgerFile();
switch lower(action)
    case 'file'
        varargout{1} = f;
    case 'load'
        if isfile(f), L = readLedger(f); else, L = freshLedger(); writeLedger(f, L); end
        varargout{1} = L;
    case 'reset'
        if isfile(f), movefile(f, strrep(f, '.json', ['_' datestr(now, 'yyyymmdd_HHMMSS') '.json'])); end
        L = freshLedger(); writeLedger(f, L);
        varargout{1} = L;
    case 'save'
        writeLedger(f, varargin{1});
    case 'add'
        L = mr001Ledger('load');
        [group, path, label, units, note] = varargin{1:5};
        if ~any(strcmp(L.path, path))
            L(end+1, :) = {0, {group}, {path}, {label}, {units}, {''}, {'unconfirmed'}, {''}, {note}, {''}};
            L = reorder(L);
            writeLedger(f, L);
        end
        varargout{1} = L;
    case 'apply'
        car = varargin{1};
        L = mr001Ledger('load');
        for k = 1:height(L)
            st = L.status{k};
            if ~any(strcmp(st, {'confirmed', 'candidate'})), continue; end
            v = decodeValue(L.value{k});
            if isempty(v) && ~ischar(v), continue; end
            car = mr001Set(car, L.path{k}, v);
        end
        varargout{1} = car; varargout{2} = L;
    otherwise
        error('mr001Ledger:action', 'Unknown action ''%s''.', action);
end
end

% ------------------------------------------------------------------------
function f = ledgerFile()
f = getenv('MR001_LEDGER');                 % tests point this at a scratch file
if ~isempty(f), return; end
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
d = fullfile(root, 'reports', 'MR001');
if ~isfolder(d), mkdir(d); end
f = fullfile(d, 'ledger.json');
end

function L = freshLedger()
R = carRegistry();
rows = {};   % group, path, label, units, status, note
% ---- MR001-only rows: identity and the inputs the registry does not list ----
rows(end+1, :) = {'Identity',   'tires.identity',                       'Tyre (make / size / compound)',    '-', 'unconfirmed', 'No TTC data: the prior tires/tire_params_prior.m is a Hoosier-class slick. Confirm the tyre the team will run.'};
rows(end+1, :) = {'Geometry',   'tires.unloadedDiameter_mm',            'Tyre unloaded diameter',           'mm', 'unconfirmed', 'Catalogue approx. diameter of the chosen tyre; the loaded radius geometry.wheelRadius_m is DERIVED from it, the vertical rate and the static corner load (carMR001).'};
rows(end+1, :) = {'Geometry',   'tires.treadWidth_mm',                  'Tyre tread width',                 'mm', 'unconfirmed', 'Catalogue tread width (contact-patch width proxy).'};
rows(end+1, :) = {'Geometry',   'tires.rimWidth_in',                    'Rim width',                        'in', 'unconfirmed', 'The rim the section width was measured on; Hoosier lists a recommended range per tyre.'};
rows(end+1, :) = {'Mass',       'tires.mass_kg',                        'Tyre mass (each)',                 'kg', 'unconfirmed', 'Catalogue weight; feeds the wheel-assembly rows of the component table.'};
rows(end+1, :) = {'Identity',   'powertrain.engine.identity',           'Engine (model / year)',            '-', 'unconfirmed', 'The suite assumes a 2006 CBR600RR (PC37). Gear ratios, dyno curve and redline all hang on the model year.'};
rows(end+1, :) = {'Identity',   'setup.damper.model',                   'Damper',                           '-', 'unconfirmed', 'Ohlins TTX25 MkII FSAE 200/57 (vendor data in the suite).'};
rows(end+1, :) = {'Identity',   'steering.rackModel',                   'Steering rack',                    '-', 'unconfirmed', 'Narrco 15T (87.88 mm/turn) in the suite.'};
rows(end+1, :) = {'Powertrain', 'powertrain.engine.dynoCsv',            'Unrestricted dyno curve (file)',   '-', 'unconfirmed', 'data/cbr600rr_dyno.csv: Akrapovic SuperFlow chassis dyno of a 2006 bike, crank torque, 2800-14400 rpm. Confirm it matches the engine year / state of tune.'};
rows(end+1, :) = {'Powertrain', 'powertrain.driveline.primary_reduction', 'Primary reduction',              '-', 'unconfirmed', 'Suite: 1.968 (81/41). Published PC37/PC40: 2.111 (76/36). Count the teeth or read the service manual.'};
for g = 1:6
    rows(end+1, :) = {'Powertrain', sprintf('powertrain.driveline.gear_ratios(%d)', g), sprintf('Gear ratio, %d%s', g, ordinal(g)), '-', 'unconfirmed', 'Service manual / tooth count of the team''s own gearbox.'}; %#ok<AGROW>
end
rows(end+1, :) = {'Powertrain', 'powertrain.engine.redline_rpm',        'Redline',                          'rpm', 'unconfirmed', 'Suite: 15500. The restricted engine makes nothing useful above ~12-13 krpm; the shift schedule uses the force crossover, not the redline.'};
rows(end+1, :) = {'Powertrain', 'powertrain.engine.launch_rpm',         'Launch rpm (clutch slip)',         'rpm', 'unconfirmed', 'Should sit at the restricted torque peak.'};
rows(end+1, :) = {'Powertrain', 'powertrain.driveline.final_drive',     'Final drive (chain)',              '-', 'output', 'DESIGNED by optimizeDriveline / optimizeEverything (sprocket teeth); confirm the sprocket catalogue instead.'};
rows(end+1, :) = {'Geometry',   'geometry.hpFront',                     'Front suspension hardpoints',      'mm', 'output', 'DESIGNED (optimizeCorner ranked / optimizeEverything) once the inputs above it are confirmed. The seed in the car is generic, not a design.'};
rows(end+1, :) = {'Geometry',   'geometry.hpRear',                      'Rear suspension hardpoints',       'mm', 'output', 'DESIGNED, as the front.'};
rows(end+1, :) = {'Geometry',   'geometry.hpRear.driveshaft.inboardPoint', 'Differential output (half-shaft inboard joint)', 'mm', 'unconfirmed', 'Packaging input: [X Y Z] car frame, left side. Sets the half-shaft plunge / angle checks.'};
C = massComponents();
for k = 1:numel(C)
    rows(end+1, :) = {'Mass', sprintf('mass.components(%d).mass_kg', k), ['Mass: ' C(k).name], 'kg', 'unconfirmed', 'Weigh it or take the CAD mass. Positions are designed (optimizeMassLayout) - confirm the ones that are fixed (driver, engine, pedals) with mass.components(k).x_mm / z_mm.'}; %#ok<AGROW>
end
% ---- every registry row ----
designed = {'setup.springRateFront_Npmm', 'setup.springRateRear_Npmm', 'setup.arbFront_NmPerDeg', 'setup.arbRear_NmPerDeg', ...
            'setup.staticCamberFront_deg', 'setup.staticCamberRear_deg', 'setup.brakeBiasFront', 'steering.rackTravel_mm', ...
            'aero.CL', 'aero.CD', 'aero.CoP_front_frac', 'aero.rearWing.angle_deg', 'geometry.hpFront.compliance.toePerFy', ...
            'geometry.hpFront.compliance.camberPerFy', 'geometry.hpRear.compliance.toePerFy', 'geometry.hpRear.compliance.camberPerFy', ...
            'powertrain.driveline.frontSprocketTeeth', 'powertrain.driveline.rearSprocketTeeth', 'mass.car_kg', 'mass.frontFraction', ...
            'mass.cgHeight_m', 'mass.unsprungPerCorner_kg', 'mass.unsprungCgHeight_m', 'mass.Izz_kgm2', 'mass.Ixx_kgm2', 'mass.Iyy_kgm2', ...
            'mass.wheelInertia_kgm2', 'chassis.torsionalStiffness_NmPerDeg', 'sim.racingLine.margin_m'};
numerics = {'Numerics'};
for k = 1:height(R)
    p = char(R.path(k));
    if any(strcmp(p, designed)) || strcmp(char(R.tag(k)), 'DERIVED') && ~startsWith(p, 'geometry.wheelbase') && ~startsWith(p, 'geometry.track')
        st = 'output';
    elseif any(strcmp(char(R.group(k)), numerics))
        st = 'output';          % solver settings, not car inputs
    else
        st = 'unconfirmed';
    end
    rows(end+1, :) = {char(R.group(k)), p, char(R.label(k)), char(R.units(k)), st, char(R.tip(k))}; %#ok<AGROW>
end
n = size(rows, 1);
L = table(zeros(n, 1), rows(:, 1), rows(:, 2), rows(:, 3), rows(:, 4), repmat({''}, n, 1), rows(:, 5), ...
          repmat({''}, n, 1), rows(:, 6), repmat({''}, n, 1), ...
          'VariableNames', {'order', 'group', 'path', 'label', 'units', 'value', 'status', 'source', 'note', 'date'});
L = reorder(L);
end

function L = reorder(L)
% walk order: by group, then by the order the rows were entered
groupOrder = {'Identity', 'Geometry', 'Mass', 'Powertrain', 'Tires', 'Chassis', 'Steering', ...
              'Brakes', 'Structure', 'Setup', 'Design', 'Aero', 'Driver', 'Numerics'};
[~, gi] = ismember(L.group, groupOrder);
gi(gi == 0) = numel(groupOrder) + 1;
L.order = gi * 1000 + (1:height(L))';
L = sortrows(L, 'order');
L.order = (1:height(L))';
end

function s = ordinal(g)
switch g, case 1, s = 'st'; case 2, s = 'nd'; case 3, s = 'rd'; otherwise, s = 'th'; end
end

function writeLedger(f, L)
S = table2struct(L);
txt = jsonencode(struct('iteration', 'MR001', 'written', datestr(now, 'yyyy-mm-dd HH:MM'), 'rows', S), 'PrettyPrint', true);
fid = fopen(f, 'w'); fwrite(fid, txt, 'char'); fclose(fid);
end

function L = readLedger(f)
J = jsondecode(fileread(f));
S = J.rows;
if iscell(S), S = [S{:}]; end
L = struct2table(S(:));
for c = {'group', 'path', 'label', 'units', 'value', 'status', 'source', 'note', 'date'}
    v = L.(c{1});
    if ~iscell(v), v = cellstr(string(v)); end
    v = cellfun(@(x) char(string(x)), v, 'UniformOutput', false);
    L.(c{1}) = v;
end
end

function v = decodeValue(txt)
if isempty(txt), v = []; return; end
try
    v = jsondecode(txt);
    if isnumeric(v) && iscolumn(v) && numel(v) > 1, v = v.'; end
catch
    v = txt;
end
end
