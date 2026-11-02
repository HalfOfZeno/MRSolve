function B = frameBaseMR003REF()
%FRAMEBASEMR003REF The team's MR003 Percy reference sketch (MR003_REF.STEP,
% SolidWorks 2025, 2 Nov 2026) as the base layout of the MR003 frame-station
% model. Same driver as MR002E (Percy v2: hip 864/220, shoulders 1101.6/648.6,
% head 1150.2/924.3 R150, 55 mm clearance circle R205, 915 mm pedal arc drawn
% at R925), same tracks 1250 / 1210 and wheelbase 1550 (SimSuite outputs);
% what changed against MR002E (read from the STEP lines / circles):
%   Main Hoop base X 1223 (was 1238.9), lean 8.0 deg (was 8.5), top tube
%   centre (1395.9, 1312.6); brace from the hoop at Z 1174 to the rear post at
%   (1709.5, 573); Front Hoop top tube centre Z 695 (was 704); steering-wheel
%   rim line (475.6, 690.7) -> (516.4, 459.3) (~31 mm further back).
B = frameBaseMR002E();
B.name = 'MR003_REF.STEP (team Percy sketch, 2 Nov 2026)';
B.fh.topZ = 695;
B.mh.x = 1223; B.mh.lean = 8.0; B.mh.braceZ = 1174;
B.post.dx = 1709.5 - 1550; B.post.zTop = 573;
B.sw = struct('top', [475.6 690.7], 'bot', [516.4 459.3], 'rimR', 12.7);
% Main Hoop bend height so the top tube centre sits at Z 1312.6 at 8.0 deg
% (the STEP gives the top, not the bend: solve the macro's construction for it)
target = 1312.6;
f = @(zb) topCentreZ(setfield(B.mh, 'zBend', zb), B.tubeR) - target; %#ok<SFLD>
B.mh.zBend = fzero(f, B.mh.zBend);
B.frame.x1 = 1709.5;
end

function z = topCentreZ(mh, r)
S.mh = mh; S.mh.x = mh.x;
cl = cosd(mh.lean); wst = (mh.zTaper - mh.baseZ) / cl; wsb = (mh.zBend - mh.baseZ) / cl;
ul = hypot(mh.y - mh.yBend, wsb - wst); uy = -(mh.y - mh.yBend) / ul; uz = (wsb - wst) / ul;
cth = -uy; th = acos(cth); sth = sin(th);
ny = -1 - cth * uy; nz = -cth * uz; nl = hypot(ny, nz); nz = nz / nl;
ws = wsb + mh.r * (sth * uz + (1 - cth) * nz);
z = mh.baseZ + ws * cl; %#ok<NASGU>
z = mh.baseZ + ws * cl + 0 * r;
end
