fn = 'runs\_dev\cadpack\engine_diff\engine_diff_mounts.md'; s = fileread(fn); n0 = strlength(s);
s = strrep(s, '10 mm, section 6', '10 mm, section 7');
s = strrep(s, 'the hoop leg passes about 18 mm from the front bolt axes in the Y view', 'the hoop leg axis passes 17.8 mm (right) and 10.5 mm (left) from the front bolt axes in the Y view');
s = strrep(s, 'with a limit near Fi x 0.85 R = ', 'with a limit near Fi x 0.85 R (my estimate: compression resultant at 0.85 of the face radius, bolt tension still at the preload) = ');
s = strrep(s, 'before freezing the stubs.', 'before freezing the stubs. The moment about the bolt axis (41 N m recurring on the right) is also above the friction capacity of that face (36 N m at the assumed preload).');
s = strrep(s, 'Welds are checked on the frame basis of the suite (305 MPa with the same factors).', 'Welds are checked on the frame basis of the suite (305 MPa with the same factors). On the 180 MPa welded-yield basis quoted in `bfeStrength` (FS T 3.2.4) the weld utilisations below would be 1.69 x higher (stub welds about 1.2); the suite sizes the tubes themselves on 305 MPa at those sections, so the welds here are as conservative as the frame, not more.');
fid = fopen(fn, 'w'); fwrite(fid, s); fclose(fid); fprintf('md %d -> %d chars\n', n0, strlength(s));
L = splitlines(string(s)); fprintf('%d lines\n', numel(L)); for k = 45:numel(L) - 88, t = L(k); if strlength(t) > 230, t = extractBefore(t, 230) + " ..."; end; fprintf('%s\n', t); end
c = splitlines(string(fileread('runs\_dev\cadpack\engine_diff\engine_diff_points.csv'))); fprintf('CSV %d lines\n', numel(c)); disp(char(c([1:4 22:24 70:72 end - 6:end - 1])));
