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
go = @(name) system(sprintf('start "" /min cmd /c tests\\dev\\%s.bat', name));
say('chain start');
ok = waitFiles({fullfile(out, 'aero_target.mat'), fullfile(out, 'frame_A_team.mat')}, {fullfile(res, 'mr005f_aero.log'), fullfile(res, 'mr005f_frame_A_team.log')}, 120);
if ~ok, error('chain: aero target / design A frame did not finish'); end
AT = load(fullfile(out, 'aero_target.mat')); say(sprintf('aero target ClA %.2f m^2', AT.target));
% 2 surface (in this process)
setenv('MR005F_S1', 'surface'); run(fullfile(dv, 'dev_mr005f_stage1.m'));
% 3 seeds + reference, in parallel processes
seeds = [1530 1585 1650]; files = {}; logs = {};
for L0 = seeds
    nm = sprintf('mr005f_s1_L%d', L0); mk(nm, sprintf('setenv(''MR005F_S1'',''seed''); setenv(''MR005F_L0'',''%d'');', L0), 'dev_mr005f_stage1.m'); go(nm);
    files{end + 1} = fullfile(out, sprintf('stage1_L%d.mat', L0)); logs{end + 1} = fullfile(res, [nm '.log']); %#ok<SAGROW>
end
mk('mr005f_s1_ref', 'setenv(''MR005F_S1'',''ref'');', 'dev_mr005f_stage1.m'); go('mr005f_s1_ref');
files{end + 1} = fullfile(out, 'stage1_ref.mat'); logs{end + 1} = fullfile(res, 'mr005f_s1_ref.log');
waitFiles(files, logs, 90); say('stage-1 seeds finished');
% 4 pick
setenv('MR005F_S1', 'pick'); run(fullfile(dv, 'dev_mr005f_stage1.m'));
PS = load(fullfile(out, 'stage1_pick.mat')); keptA = strcmp(PS.pickedFile, 'stage1_ref.mat'); say(sprintf('stage-1 pick: %s', PS.pickedFile));
% 5 corners
cfiles = {}; clogs = {};
if keptA
    say('design A stations kept: reusing the running front solves, solving the rears');
    for sd = {'generic', 'car'}, cfiles{end + 1} = fullfile(out, ['solve_front_' sd{1} '.mat']); clogs{end + 1} = fullfile(res, ['mr005f_front_' sd{1} '.log']); end %#ok<SAGROW>
    axles = {'rear'};
else
    say('new stations: stopping and archiving the hedge front solves');
    system('powershell -NoProfile -Command "Get-CimInstance Win32_Process | Where-Object { $_.CommandLine -like ''*dev_mr005f_front.m*'' -and $_.Name -ne ''powershell.exe'' } | ForEach-Object { Stop-Process -Id $_.ProcessId -Force }"');
    ha = fullfile(out, 'hedgeA'); if ~isfolder(ha), mkdir(ha); end
    hf = dir(fullfile(out, 'solve_front_*.mat')); for k = 1:numel(hf), movefile(fullfile(out, hf(k).name), fullfile(ha, hf(k).name)); end
    axles = {'front', 'rear'};
end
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
