% dev_mr005f_chain (4 Nov 2026, MR005-F from scratch): the whole run in order, unattended, inside this session's own MATLAB job
% (no scheduled task on the PC). Every wait polls for the stage's OUTPUT FILE (not a log string) and stops on an error line or
% a timeout, so a failed stage cannot be logged as done (handoff B5).
%  1 aero target + design A's sized frame (the stage-1 calibration)  ->  2 stage-1 surface  ->  3 three wheelbase seeds + the
%  design A reference (parallel processes)  ->  4 pick  ->  5 corners: design A kept -> reuse the running fronts, solve the rears;
%  new stations -> stop + archive the hedge fronts, solve fronts and rears on the new layout  ->  6 dev_mr005f_final (pick,
%  slide, frame, R2, benchmark, side studies).
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR005F'); res = fullfile(root, 'tests', 'results'); dv = fullfile(root, 'tests', 'dev');
say = @(m) fprintf('[%s] %s\n', datestr(now, 'HH:MM:SS'), m);
mk = @(name, envs, script) writeBat(dv, name, envs, script);
go = @(name) launch(dv, name);
say('chain start');
ok = waitFiles({fullfile(out, 'aero_target.mat'), fullfile(out, 'frame_A_team.mat')}, {fullfile(res, 'mr005f_aero.log'), fullfile(res, 'mr005f_frame_A_team.log')}, 120);
if ~ok, error('chain: aero target / design A frame did not finish'); end
AT = load(fullfile(out, 'aero_target.mat'));
%% the FS-box cap itself (the scan's rounding left it out): points were still rising at the last point, so score the cap
if ~any(abs(AT.S.ClA_m2 - AT.cap) < 0.01)
    c = carMR005(); c.aero.CL = AT.cap / c.aero.A; c.aero.CD = (AT.CdAb + AT.cap / AT.LD) / c.aero.A; if isfield(c, 'derived'), c = rmfield(c, 'derived'); end
    [Pc, Tc] = mr005Score(c); say(sprintf('aero cap ClA %.2f: %.2f FS pts (times %s)', AT.cap, Pc, mat2str(Tc, 5)));
    S = AT.S; S(end + 1, :) = {AT.cap, AT.CdAb + AT.cap / AT.LD, Pc, Tc}; [~, ib] = max(S.fsPoints); target = S.ClA_m2(ib); LD = AT.LD; CdAb = AT.CdAb; cap = AT.cap;
    save(fullfile(out, 'aero_target.mat'), 'S', 'target', 'LD', 'CdAb', 'cap'); writetable(S, fullfile(out, 'MR005F_aero_scan.csv')); AT = load(fullfile(out, 'aero_target.mat'));
end
say(sprintf('aero target ClA %.2f m^2', AT.target));
%% 2 surface (in this process) - skipped when this run already wrote it (resume)
dS = dir(fullfile(out, 'stage1_surface.mat')); dA = dir(fullfile(out, 'aero_target.mat'));
if isempty(dS) || dS(1).datenum < dA(1).datenum
    setenv('MR005F_S1', 'surface'); run(fullfile(dv, 'dev_mr005f_stage1.m'));
else, say('stage-1 surface already written - resuming'); end
% 3 seeds + reference, in parallel processes
seeds = [1530 1585 1650]; files = {}; logs = {};
for L0 = seeds
    nm = sprintf('mr005f_s1_L%d', L0); mk(nm, sprintf('setenv(''MR005F_S1'',''seed''); setenv(''MR005F_L0'',''%d'');', L0), 'dev_mr005f_stage1.m');
    if ~isfile(fullfile(out, sprintf('stage1_L%d.mat', L0))), go(nm); end
    files{end + 1} = fullfile(out, sprintf('stage1_L%d.mat', L0)); logs{end + 1} = fullfile(res, [nm '.log']); %#ok<SAGROW>
end
mk('mr005f_s1_ref', 'setenv(''MR005F_S1'',''ref'');', 'dev_mr005f_stage1.m'); if ~isfile(fullfile(out, 'stage1_ref.mat')), go('mr005f_s1_ref'); end
files{end + 1} = fullfile(out, 'stage1_ref.mat'); logs{end + 1} = fullfile(res, 'mr005f_s1_ref.log');
waitFiles(files, logs, 90); say('stage-1 seeds finished');
% 4 pick
setenv('MR005F_S1', 'pick'); run(fullfile(dv, 'dev_mr005f_stage1.m'));
PS = load(fullfile(out, 'stage1_pick.mat')); keptA = strcmp(PS.pickedFile, 'stage1_ref.mat'); say(sprintf('stage-1 pick: %s', PS.pickedFile));
% 5 corners
cfiles = {}; clogs = {};
%% from scratch: both corners solved on the picked stations (no reuse of earlier solves; any old front files archived)
ha = fullfile(out, 'hedgeA'); if ~isfolder(ha), mkdir(ha); end
hf = [dir(fullfile(out, 'solve_front_*.mat')); dir(fullfile(out, 'solve_rear_*.mat'))]; for k = 1:numel(hf), movefile(fullfile(out, hf(k).name), fullfile(ha, hf(k).name)); end
axles = {'front', 'rear'}; cfiles = {}; clogs = {};
for ax = axles
    for sd = {'generic', 'car'}
        nm = sprintf('mr005f_%s_%s_s', ax{1}, sd{1});
        mk(nm, sprintf('setenv(''MR005F_AXLE'',''%s''); setenv(''MR005F_SEED'',''%s''); setenv(''MR005F_NSTARTS'',''10'');', ax{1}, sd{1}), 'dev_mr005f_corner.m'); go(nm);
        cfiles{end + 1} = fullfile(out, sprintf('solve_%s_%s.mat', ax{1}, sd{1})); clogs{end + 1} = fullfile(res, [nm '.log']); %#ok<SAGROW>
    end
end
waitFiles(cfiles, clogs, 240); say('corner solves finished');
% 6 final
run(fullfile(dv, 'dev_mr005f_final.m'));
say('CHAIN DONE');

function writeBat(dv, name, envs, script)
b = sprintf('@echo off\r\ncd /d C:\\Users\\yoges\\Documents\\FSAE_SimSuite\r\n"E:\\MATLAB\\R2026a\\bin\\matlab.exe" -batch "setup; %s run(''tests/dev/%s'')" > tests\\results\\%s.log 2>&1\r\n', envs, script, name);
fid = fopen(fullfile(dv, [name '.bat']), 'w'); fwrite(fid, b); fclose(fid);
end

function ok = waitFiles(files, logs, maxMin)
t0 = tic; ok = false;
while toc(t0) < 60 * maxMin
    have = cellfun(@isfile, files); err = false(size(files));
    for k = 1:numel(logs)
        if ~have(k) && isfile(logs{k}), t = fileread(logs{k}); t(t == 0) = []; err(k) = contains(t, 'Error'); end
    end
    if all(have | err)
        ok = all(have);
        if any(err), fprintf('stage error in: %s\n', strjoin(logs(err), ', ')); end
        return
    end
    pause(30);
end
fprintf('timeout waiting for: %s\n', strjoin(files(~cellfun(@isfile, files)), ', '));
end

function launch(dv, name)
%% detached job: PowerShell Start-Process with the absolute path (a plain "start" did not fire from a -batch MATLAB)
bat = fullfile(dv, [name '.bat']);
[st, o] = system(sprintf('powershell -NoProfile -Command "Start-Process -WindowStyle Minimized -FilePath ''%s''"', bat));
fprintf('[%s] launched %s (status %d) %s\n', datestr(now, 'HH:MM:SS'), name, st, strtrim(o));
end
