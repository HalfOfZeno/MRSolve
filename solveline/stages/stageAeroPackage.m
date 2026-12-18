function out = stageAeroPackage(spec, in, rc)
%STAGEAEROPACKAGE Stage 'Aero package' (18 Nov 2026, SHADOW runs/_dev/dash; merge to solveline/stages): the aero map
% family, its scored configurations and the wing envelopes on the frame, for the dashboard page pageAero.
%
%   def = stageAeroPackage()               stage definition
%   out = stageAeroPackage(spec, in, rc)   run it
%
% READS (stage options; defaults are the rev A shadow locations):
%   .indexFile     runs/_dev/aero_revA/aero_map_MR003_revA_index.csv (aeroMapFamily loads it and every map it names)
%   .scoreFile     runs/_dev/aero_revA/score_revA.mat (table T: aero uncapped capped barF barR - fsScoreCar per map)
%   .carFile       runs/_dev/frame2/r6_inputs.mat (car5.aero static ride heights; aeroO wing mount nodes)
%   .skeletonFile  runs/_dev/frame2/MR003_frame_r6_skeleton.csv (frame lines, tyre, META wing_loads)
%   .geometryFile  data/car/MR003/MR003_aero_geometry_revA.csv (wing constants of the rev A map generator)
% It never scores: the points are read from the score file. The FS 2027 T 8.2 limits are the ones aero/designAero.m
% codes (lines 96-99): 700 mm ahead of the front tyres and 250 mm behind the rear tyres (T 8.2.3), rear devices below
% 1100 mm (T 8.2.1 b), 350 mm ahead of the front tyres' leading edge (T 8.2.1 a).
% OUTPUT out: .specId .specHash .files .maps (struct array) .static .sidecar .scores .geom .frameSeg .params
%   .wingLoads .rule .mounts
if nargin == 0, out = definition(); return, end
rc.progress(0, 'aeroMapFamily');
fam = aeroMapFamily(in.files.index);
n = numel(fam.maps);
maps = struct('config', {}, 'hFW0_mm', {}, 'fwHole', {}, 'rwHole', {}, 'hF_mm', {}, 'hR_mm', {}, 'ClA', {}, 'CdA', {}, ...
    'CoP', {}, 'ClA_F', {}, 'ClA_R', {}, 'file', {});
for k = 1:n
    m = fam.maps{k}; [~, fn, fe] = fileparts(m.file);
    maps(k) = struct('config', m.config, 'hFW0_mm', m.hFW0_mm, 'fwHole', m.fwHole, 'rwHole', m.rwHole, 'hF_mm', m.hF_mm(:)', ...
        'hR_mm', m.hR_mm(:)', 'ClA', m.ClA, 'CdA', m.CdA, 'CoP', m.CoP, 'ClA_F', m.ClA_F, 'ClA_R', m.ClA_R, 'file', [fn fe]);
end
I = fam.index;
sc = struct('basis', char(I.basis(1)), 'cfdFactor', I.cfdFactor_recommended(1), 'cfdFactorSd', I.cfdFactor_sd(1), ...
    'yaw5', I.yawFactor_5deg(1), 'yaw10', I.yawFactor_10deg(1), 'V_ref', I.V_ref(1), 'source', char(I.source(1)));
L = load(in.files.car, 'car5', 'aeroO');
st = struct('hF_mm', L.car5.aero.rideHeightFront_mm, 'hR_mm', L.car5.aero.rideHeightRear_mm);
Q = load(in.files.score, 'T'); T = Q.T;
scores = struct('label', T.aero', 'uncapped', num2cell(T.uncapped'), 'capped', num2cell(T.capped'), ...
    'barF', num2cell(T.barF'), 'barR', num2cell(T.barR'));
Gt = readtable(in.files.geometry, 'Delimiter', ',', 'TextType', 'char');
geom = struct();
for k = 1:height(Gt), geom.(Gt.key{k}) = Gt.value(k); end
[seg, param, meta] = readSkeleton(in.files.skeleton);

out = struct();
out.specId = spec.id; out.specHash = spec.hash;
out.files = struct('index', relName(in.files.index, rc.codeRoot), 'score', relName(in.files.score, rc.codeRoot), ...
    'car', relName(in.files.car, rc.codeRoot), 'skeleton', relName(in.files.skeleton, rc.codeRoot), ...
    'geometry', relName(in.files.geometry, rc.codeRoot));
out.maps = maps; out.static = st; out.sidecar = sc; out.scores = scores;
out.geom = geom; out.geomRows = table2struct(Gt);
out.frameSeg = seg; out.params = param;
out.wingLoads = ''; if isfield(meta, 'wing_loads'), out.wingLoads = meta.wing_loads; end
out.rule = struct('ahead_mm', 700, 'behind_mm', 250, 'rearMaxZ_mm', 1100, 'frontMaxZ_mm', 350, ...
    'source', 'aero/designAero.m lines 96-99 (FS 2027 T 8.2.1, T 8.2.3)');
out.mounts = struct('FW', vertcat(L.aeroO.FW{2:2:end}), 'RW', vertcat(L.aeroO.RW{2:2:end}), ...
    'names', {[L.aeroO.FW(1:2:end), L.aeroO.RW(1:2:end)]});
rc.progress(1, sprintf('%d maps', n));
end

function def = definition()
def = struct();
def.name = 'aeroPackage';
def.deps = {'fn:aeroMapFamily', 'fn:aeroMapFromTable'};
def.needs = {};
def.options = {'indexFile', 'scoreFile', 'carFile', 'skeletonFile', 'geometryFile'};
def.inputs = @inputs;
def.summary = @summary;
end

function [in, key] = inputs(spec, up, sopts, rc) %#ok<INUSL>
d = fullfile(rc.codeRoot, 'runs', '_dev');
f = struct('index', opt(sopts, 'indexFile', fullfile(d, 'aero_revA', 'aero_map_MR003_revA_index.csv')), ...
    'score', opt(sopts, 'scoreFile', fullfile(d, 'aero_revA', 'score_revA.mat')), ...
    'car', opt(sopts, 'carFile', fullfile(d, 'frame2', 'r6_inputs.mat')), ...
    'skeleton', opt(sopts, 'skeletonFile', fullfile(d, 'frame2', 'MR003_frame_r6_skeleton.csv')), ...
    'geometry', opt(sopts, 'geometryFile', fullfile(rc.codeRoot, 'data', 'car', 'MR003', 'MR003_aero_geometry_revA.csv')));
need = struct2cell(f)';
for k = 1:numel(need)
    if ~isfile(need{k}), error('MRSolve:aeroPackage:file', 'Input file not found: %s', need{k}); end
end
dm = dir(fullfile(fileparts(f.index), '*.csv'));
in = struct('files', f);
key = struct('files', slHashFiles([need, fullfile({dm.folder}, {dm.name})], rc.codeRoot));
end

function s = summary(out)
[~, i] = max([out.scores.uncapped]);
s = struct('specId', out.specId, 'nMaps', numel(out.maps), 'bestScored', out.scores(i).label, ...
    'bestUncapped', out.scores(i).uncapped, 'bestCapped', out.scores(i).capped);
end

function [seg, param, meta] = readSkeleton(file)
tx = splitlines(string(fileread(file)));
P = struct(); param = struct(); meta = struct(); seg = zeros(0, 6);
for pass = 1:2
    for i = 1:numel(tx)
        c = strsplit(char(tx(i)), ',', 'CollapseDelimiters', false);
        if pass == 1
            switch c{1}
                case 'POINT', P.(vn(c{2})) = [str2double(c{4}), str2double(c{5}), str2double(c{6})];
                case 'PARAM', param.(vn(c{2})) = str2double(c{3});
                case 'META', meta.(vn(c{2})) = strjoin(c(3:end), ',');
            end
        elseif strcmp(c{1}, 'MEMBER')
            seg(end + 1, :) = [P.(vn(c{3})), P.(vn(c{4}))]; %#ok<AGROW>
        elseif strcmp(c{1}, 'HOOP')
            cp = strsplit(c{7}, ';');
            for j = 1:numel(cp) - 1
                a = strsplit(cp{j}, ':'); b = strsplit(cp{j + 1}, ':');
                seg(end + 1, :) = [P.(vn(a{1})), P.(vn(b{1}))]; %#ok<AGROW>
            end
        end
    end
end
end

function s = vn(s), s = matlab.lang.makeValidName(strtrim(s)); end
function v = opt(s, f, d), if isfield(s, f), v = char(s.(f)); else, v = d; end, end

function r = relName(f, root)
r = strrep(f, '\', '/'); b = [strrep(root, '\', '/') '/'];
if startsWith(lower(r), lower(b)), r = r(numel(b) + 1:end); end
end
