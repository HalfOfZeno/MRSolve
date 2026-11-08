% dev_mr005f_wait (4 Nov 2026): waits for the three MR005-F front solves (solve file written, or the log ended), then runs
% dev_mr005f_final. Plain MATLAB polling inside this session's job - no scheduled task on the PC.
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR005F'); seeds = {'generic', 'car', 'mr005'}; t0 = tic;
while toc(t0) < 4 * 3600
    done = false(1, 3);
    for k = 1:3
        lg = fullfile(root, 'tests', 'results', ['mr005f_front_' seeds{k} '.log']); tx = ''; if isfile(lg), tx = fileread(lg); tx(tx == 0) = []; end
        done(k) = isfile(fullfile(out, ['solve_front_' seeds{k} '.mat'])) && contains(tx, 'S2F DONE') || contains(tx, 'Error');
    end
    if all(done), break, end
    pause(60);
end
fprintf('front solves finished (%.0f min), %s\n', toc(t0) / 60, datestr(now));
run(fullfile(root, 'tests', 'dev', 'dev_mr005f_final.m'));
