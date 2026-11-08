function msg = mr002f_pkg_job(fronts, rears, csvName)
%MR002F_PKG_JOB (6 Nov 2026) package build (dev_mr002f_build + readme, no re-score) then the skeleton CSV export to
% reports/MR002F/CAD/<csvName> - on a worker, so the client MATLAB stays responsive
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); addpath(genpath(root)); cd(root);
od = fullfile(root, 'reports', 'MR002F', 'CAD'); msg = 'ok';
try
    mr002f_build_job(fronts, rears);
    exportSkeletonCSV(fullfile(od, 'MR002F_variables.txt'), fullfile(od, csvName));
catch e
    msg = getReport(e, 'extended', 'hyperlinks', 'off');
end
fid = fopen(fullfile(od, 'pkg_done.txt'), 'w'); fprintf(fid, '%s\n%s\n', datestr(now), msg); fclose(fid);
end
