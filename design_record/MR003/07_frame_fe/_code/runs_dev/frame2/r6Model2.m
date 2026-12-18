function [M, info] = r6Model2(I, sel, mounts0)
%R6MODEL2 MR003 frame r6 builder WITH the engine as a stressed member and its lower rear boss (18 Nov 2026, SHADOW frame2).
% As r6Model, plus:
%  - engine rear LOWER hanger boss (CBR600RR_2006.STEP circle centres, 18 Nov 2026: CAD (650.5 / 781.5, 843.90, -169.53) -> car X 1505.1 Z 253.5, Y -64.7 / +66.3, boss R 13 / 16; the first cloud fit read X 1502 Z 252): nodes ELa / ELb
%  - the crankcase as a rigid body between its six bosses (cls engine, tube ENG 80 x 6; not tube mass, not sized)
%  - carrier plates (cls plate): quadrilateral EC - DHa - DLa - ELa with the diagonal DHa - ELa, and the mirror set on ED / ELb
%    (the plate bolts to both rear bosses, so the chain loop closes inside engine + plates: screen with chain false)
% sel: optional members PMEC PTEC PTCU RFR CLDLr CUDHr CEEC BXFT F1x cockpitFloorX; base stiffness members floorXbb bhDiag are
% ON unless sel contains noFloorXbb / noBhDiag.
S = I.S; o = struct('brace','CT','frontBay','D19','usisZ',386,'diffLat','c');
o.pool = {'topX','floorX'}; if ~any(strcmp(sel, 'noFloorXbb')), o.pool{end + 1} = 'floorXbb'; end; if ~any(strcmp(sel, 'noBhDiag')), o.pool{end + 1} = 'bhDiag'; end
pl = intersect(sel, {'F1x','cockpitFloorX'}); o.pool = [o.pool, pl(:)'];
G = mounts0.G; o.extraNodes = struct('EA',G(1,:),'EB',G(2,:),'EC',G(3,:),'ED',G(4,:),'HX',mounts0.HX,'ELa',[1505.1 66.3 253.5],'ELb',[1505.1 -64.7 253.5]);
o.extraCentre = {'EA','EB','EC','ED','HX','ELa','ELb'};
M0 = bfeModelR3(S, I.hpF, I.hpR, o); n = M0.allNodes;
o.extraNodes.DLa = [n.PB(1) + 40, n.DLa(2), 68.7]; o.extraNodes.DLb = [n.PB(1) + 40, n.DLb(2), 68.7];
o.extraNodes.DHa = [n.DHa(1), n.DHa(2), 421]; o.extraNodes.DHb = [n.DHb(1), n.DHb(2), 421];
x = {'F7','HX','y','strength','N','FH-plane X, upper half'; 'HX','F1_','y','strength','N','FH-plane X, lower half';
     'M8_','EA','n','mount','C','engine front right stub'; 'M8','EB','n','mount','C','engine front left stub';
     'DHa','EC','n','plate','A','carrier plate L (stand-in)'; 'DLa','ELa','n','plate','A','carrier plate L (stand-in)'; 'DHa','ELa','n','plate','A','carrier plate L diagonal (stand-in)';
     'DHb','ED','n','plate','A','carrier plate R (stand-in)'; 'DLb','ELb','n','plate','A','carrier plate R (stand-in)'; 'DHb','ELb','n','plate','A','carrier plate R diagonal (stand-in)'};
eb = {'EA','EB','EC','ED','ELa','ELb'};
for i = 1:5, for j = i + 1:6, x(end + 1, :) = {eb{i}, eb{j}, 'n', 'engine', 'ENG', 'crankcase (rigid stand-in)'}; end, end %#ok<AGROW>
A = struct();
A.PMEC = {'PM','EC','n','mount','N','rear post to the engine boss, over the chain (left)'; 'PM_','ED','n','mount','N','rear post to the engine boss (right)'};
A.PTEC = {'PT','EC','n','mount','N','post top to the engine boss (left)'; 'PT_','ED','n','mount','N','post top to the engine boss (right)'};
A.PTCU = {'PT','CU','y','strength','N','side diagonal above the half-shaft window (aero r1 ask: RW Fx)'};
A.RFR = {'PB_','DHb','n','strength','N','rear-face diagonal, right (no chain on this side)'};
A.CLDLr = {'CL_','DLb','n','strength','N','carrier bottom to RLFAI node, right'};
A.CUDHr = {'CU_','DHb','n','strength','N','carrier top to RUFAI node, right'};
A.BXFT = {'BX','FT','y','strength','N','damper node out-of-plane strut to the FH top'};
for k = 1:numel(sel), if isfield(A, sel{k}), x = [x; A.(sel{k})]; end, end %#ok<AGROW>
o.extraMembers = x; M = bfeModelR3(S, I.hpF, I.hpR, o); M.tubes.ENG = [80 6];   % stiff enough (K converged from 60 x 6 up) without wrecking the conditioning
j = strcmp(M.members.cls, 'carrier'); M.members.cls(j) = {'plate'}; M.members.tube(j) = {'A'};
M = bfeSplit(M, 'M1', 'M8', 'ME', [n.M1(1) n.M1(2) 300]);
if any(strcmp(sel, 'CEEC')), ce = n.CU + (n.CT - n.CU) * (460 - n.CU(3)) / (n.CT(3) - n.CU(3)); M = bfeSplit(M, 'CT', 'CU', 'CE', ce);
    M.members = [M.members; cell2table({'CE','EC','n','mount','N','cage front post (Z 460) to the engine rear boss, left only (the right side hits the engine)'}, 'VariableNames', M.members.Properties.VariableNames)]; end
M.members = [M.members; cell2table({'ME_','EA','n','plate','C','front boss gusset to the MH leg (stand-in)'; 'ME','EB','n','plate','C','front boss gusset to the MH leg (stand-in)'}, 'VariableNames', M.members.Properties.VariableNames)];
info = struct('sel', {sel});
end
