c2 = readlines(fin);
im = find(startsWith(c2, 'META,gusset_kg'), 1); c2(im) = sprintf('META,gusset_kg,%.2f as sized and scored (%d overstressed member ends; a pair of 80 x 1.6 plates per end; 0.080 kg per pair); the %d GUSSET rows below are the locations: a gusset between two members serves both of their ends at that node', 0.08 * r62.hot, r62.hot, numel(out));
it = find(startsWith(c2, 'META,total_kg'), 1); c2(it) = sprintf('META,total_kg,%.2f (tubes %.2f + gussets %.2f as sized and scored)', r62.tubeKg + 0.08 * r62.hot, r62.tubeKg, 0.08 * r62.hot);
if strlength(c2(end)) == 0, c2(end) = []; end
writelines(c2, fin); fprintf('%s\n%s\n', c2(im), c2(it));
copyfile(fin, fullfile(PD, '1_frame')); copyfile(fin, fullfile(F2, 'MR003_frame_r6p2_skeleton.csv')); copyfile(fin, 'C:\Users\yoges\OneDrive\FSAE_2026\ReferenceComponents\_claude_view\MR003_frame_r6p2_skeleton.csv');
d = dir(fullfile(PD, '**', '*')); d = d(~[d.isdir]); for k = 1:numel(d), fprintf('%8d  %s\n', d(k).bytes, strrep(fullfile(d(k).folder, d(k).name), PD, '')); end
