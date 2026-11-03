function t = tabRange()
%TABRANGE Suspension-pickup tab length range, mm = hole centre to the tube surface (3 Nov 2026), one source for the corner
% boxes (frameCornerBoxes) and the CAD export check (exportFrameVariables).
%   upper 25 : team rule (MR002 tab practice).
%   lower 14 : MR003 inboard hardware = 5/16" (M8) rod ends in double-shear clevis tabs (user, 3 Nov). The rod-end head
%              must clear the tube and the tab's root fillet weld at full articulation: head radius 9.5 (head OD ~19 mm,
%              5/16" catalogue rod ends) + fillet leg ~3 + 1 clearance = 13.5 -> 14. Confirm against the exact rod-end part.
%   FS T 10.1.4 / FSAE: suspension tabs are exempt from the e/D >= 1.5 primary-structure rule; edge distance BEYOND the
%   hole (free end) is a tab-drawing item (lug practice e/D >= 1.5 recommended).
t = [14 25];
end
