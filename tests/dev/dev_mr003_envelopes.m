% dev_mr003_envelopes (4 Nov 2026): oversized keep-out envelopes for the parts still to be designed / bought (user 4 Nov:
% "leave reasonable / oversized envelopes"), placed clear of engine / diff / frame / rear links / chain / half shafts
% (chassis/packagingEnvelopes.m). Appends ENV_<NAME>_X0..Z1 to MR003_variables.txt (macro add-on draws them), writes
% MR003_envelopes.csv and the free-space map behind the firewall (fuel cell has to be a shaped tank).
warning('off', 'all');
root = fileparts(fileparts(fileparts(mfilename('fullpath')))); out = fullfile(root, 'reports', 'MR003');
Ly = load(fullfile(out, 'MR003_layout.mat')); car = carMR003();
mt = readtable(fullfile(out, 'MR003_mass_table.csv'));
[P, info] = packagingEnvelopes(Ly.S, car, struct('massTable', mt));
disp(P(:, {'name', 'size_mm', 'centre', 'shift_mm', 'region'}));
T = table(P.name, P.size_mm, P.lo, P.hi, P.centre, P.comMassTable, P.shift_mm, P.region, P.note, 'VariableNames', ...
    {'name', 'size_mm', 'lo', 'hi', 'centre', 'massTableCoM', 'shift_mm', 'region', 'basis'});
writetable(T, fullfile(out, 'MR003_envelopes.csv'));
% free space behind the firewall per 50 mm X slice (for the fuel cell)
[cx, cy, cz] = ndgrid(info.gx, info.gy, info.gz); F = info.freeMask; rows = zeros(0, 7);
for xs = 1150:50:1700
    s = F & cx >= xs & cx < xs + 50;
    if nnz(s), rows(end + 1, :) = [xs, xs + 50, nnz(s) * 1e3 / 1e6, min(cy(s)), max(cy(s)), min(cz(s)), max(cz(s))]; end %#ok<SAGROW>
end
writetable(array2table(rows, 'VariableNames', {'x0', 'x1', 'free_L', 'y_min', 'y_max', 'z_min', 'z_max'}), fullfile(out, 'MR003_fuel_free_space.csv'));
fprintf('free behind the firewall (inside rails, Z <= 450): %.1f L\n', info.freeBehindFW_L);
% append the envelopes to the CAD variable file
fid = fopen(fullfile(out, 'MR003_variables.txt'), 'a');
for i = 1:height(P)
    if any(isnan(P.lo(i, :))), continue, end
    nm = upper(regexprep(P.name{i}, '\W+', '_'));
    ax = 'XYZ';
    for a = 1:3, fprintf(fid, '"ENV_%s_%s0" = %.4f\n"ENV_%s_%s1" = %.4f\n', nm, ax(a), P.lo(i, a), nm, ax(a), P.hi(i, a)); end
end
fclose(fid);
fprintf('ENVELOPES DONE %s\n', datestr(now));
