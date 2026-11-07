function mr002f_interim_job()
%MR002F_INTERIM_JOB (5 Nov 2026) interim package r90 front + r65 rear (RLFAI at MH base) so CAD can start; final rebuild after r74
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); od = fullfile(root, 'reports', 'MR002F', 'CAD');
bk = fullfile(root, 'reports', 'MR002F', 'CAD_r90_r92'); if ~isfolder(bk), copyfile(od, bk); end
msg = 'ok';
try
    mr002f_build_job('solve_front_car_r90_kw\.mat', 'solve_rear_car_r65_lbd\.mat');
    exportSkeletonCSV(fullfile(od, 'MR002F_variables.txt'));
catch e, msg = getReport(e, 'extended', 'hyperlinks', 'off'); end
fid = fopen(fullfile(od, 'interim_done.txt'), 'w'); fprintf(fid, '%s\n%s\n', datestr(now), msg); fclose(fid);
end
