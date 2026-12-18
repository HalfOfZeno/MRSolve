function h11_rev3()
%H11_REV3 Rows revision r3 (19 Nov 2026): edits rows_block_hosts11.txt / rows_names_hosts11.txt in place, then h11_patch.
%  (e) clevis spacing on the whole rocker axle (the existing row only looks at the two ear points: the R05B r2 result put
%      the RURAI bolt centre 26 mm from the axle line BETWEEN the ears, each ear being 28 mm or more away);
%  RF.damperHostSpan: sampling of the damper against its own host tube (default = the existing rule 0.25 .. 0.75, 5 samples).
H11 = fileparts(mfilename('fullpath')); fb = fullfile(H11, 'rows_block_hosts11.txt'); fn = fullfile(H11, 'rows_names_hosts11.txt');
b = strrep(fileread(fb), sprintf('\r\n'), newline); n = strrep(fileread(fn), sprintf('\r\n'), newline);
if contains(b, 'gSp'), h11_patch(); return, end
a = '%      samples: the rocker arms from the axis (r 20), the damper (r 25) and the pushrod (r 8) as in (c).';
b = one(b, a, [a newline ...
    '%  (e) clevis spacing on the whole axle (r3), one row:   g = sepMin - min over the pickups of dist(pickup bolt centre, segment [p1, p2])' newline ...
    '%      pickups = RF.hm.share (the wishbone pickups on the host nodes and the rear toe-link inner), sepMin = 28 mm (2 ear radii' newline ...
    '%      at e/D 1.5 on M8 + 2 x 2 mm, the existing clevis-spacing value). The existing row measures to the two ear points p1, p2' newline ...
    '%      only, so the hub between the ears could pass closer to a wishbone tab than either ear.']);
a = 'Qdh = RDk + linspace(0.25, 0.75, 5).'' .* (eyeF - RDk);';
b = one(b, a, 'Qdh = RDk + linspace(dhs(1), dhs(2), dhs(3)).'' .* (eyeF - RDk);');
a = '    gRk = -inf(nT, 1); gDb = -inf(nT, 1);';
b = one(b, a, ['    dhs = getfield_or(RF, ''damperHostSpan'', [0.25 0.75 5]);   % damper against its own host: the existing rule''s samples' newline a]);
a = '    gRF = [gAx; gEy; gRk; gDb; gPr; gIE];';
b = one(b, a, ['    dSp = inf; shF = RF.hm.share; axv = c.rocker.p2 - c.rocker.p1;                                                    % (e)' newline ...
    '    for js = 1:numel(shF), Rs = ptA(c, shF(js).src); ts = min(max(((Rs - c.rocker.p1) * axv.'') / (axv * axv.''), 0), 1); dSp = min(dSp, norm(Rs - (c.rocker.p1 + ts * axv))); end' newline ...
    '    gSp = RF.hm.sepMin - dSp; d.rfPickupToAxle = dSp;' newline '    gRF = [gAx; gEy; gRk; gDb; gPr; gIE; gSp];']);
a = '        for jq = 1:numel(RF.ie), rowNames{end + 1, 1} = [''(d) i/e '' RF.ie(jq).name]; end %#ok<AGROW>';
n = one(n, a, [a newline '        rowNames{end + 1, 1} = ''(e) pickup clevis to the rocker axle >= 28'';']);
f = fopen(fb, 'w'); fwrite(f, b); fclose(f); f = fopen(fn, 'w'); fwrite(f, n); fclose(f); h11_patch();
end

function s = one(s, a, b)
k = numel(strfind(s, a)); assert(k == 1, 'anchor found %d times: %s', k, a(1:min(end, 50))); s = strrep(s, a, b);
end
