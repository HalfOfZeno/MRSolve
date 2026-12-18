function [M, info] = r6Model(I, sel, mounts0)
%R6MODEL MR003 frame r6 candidate builder (18 Nov 2026, SHADOW frame2). r5b core (CT brace, D19 front bay, USIS 386, diff
% laterals c, top X, front floor X, bulkhead floor X, bulkhead diagonal, FH-plane X) with:
%  - diff lateral nodes moved for the chain belt with C laterals: DL 40 mm aft of RLRAI at Z 68.7, DH at Z 421
%  - carriers as PLATE stand-ins (cls plate, tube A): triangles DLa-DHa-EC and DLb-DHb-ED (the diff carrier plates)
%  - front engine bosses: stub M8-EA / EB + gusset stand-in to the MH leg at Z 300 (node ME, splits M1-M8)
%  - no CU-EC / CU_-ED (they pass through the engine at the R05A cage)
% sel: any of PMEC PTEC PTCU RFR CLDLr CUDHr CEEC BXFT F1x cockpitFloorX  (see the member notes)
% Plate stand-ins are NOT tube mass (r6Mass) and are not sized (r6Size).
S = I.S; o = struct('brace','CT','frontBay','D19','usisZ',386,'diffLat','c');
o.pool = {'topX','floorX','floorXbb','bhDiag'}; pl = intersect(sel, {'F1x','cockpitFloorX'}); o.pool = [o.pool, pl(:)'];
G = mounts0.G; o.extraNodes = struct('EA',G(1,:),'EB',G(2,:),'EC',G(3,:),'ED',G(4,:),'HX',mounts0.HX); o.extraCentre = {'EA','EB','EC','ED','HX'};
M0 = bfeModelR3(S, I.hpF, I.hpR, o); n = M0.allNodes;
o.extraNodes.DLa = [n.PB(1) + 40, n.DLa(2), 68.7]; o.extraNodes.DLb = [n.PB(1) + 40, n.DLb(2), 68.7];
o.extraNodes.DHa = [n.DHa(1), n.DHa(2), 421]; o.extraNodes.DHb = [n.DHb(1), n.DHb(2), 421];
x = {'F7','HX','y','strength','N','FH-plane X, upper half'; 'HX','F1_','y','strength','N','FH-plane X, lower half';
     'M8_','EA','n','mount','C','engine front right stub'; 'M8','EB','n','mount','C','engine front left stub';
     'DHa','EC','n','plate','A','carrier plate L (stand-in)'; 'DLa','EC','n','plate','A','carrier plate L (stand-in)';
     'DHb','ED','n','plate','A','carrier plate R (stand-in)'; 'DLb','ED','n','plate','A','carrier plate R (stand-in)'};
A = struct();
A.PMEC = {'PM','EC','n','mount','N','rear post to the engine boss, over the chain (left)'; 'PM_','ED','n','mount','N','rear post to the engine boss (right)'};
A.PTEC = {'PT','EC','n','mount','N','post top to the engine boss (left)'; 'PT_','ED','n','mount','N','post top to the engine boss (right)'};
A.PTCU = {'PT','CU','y','strength','N','side diagonal above the half-shaft window (aero r1 ask: RW Fx)'};
A.RFR = {'PB_','DHb','n','strength','N','rear-face diagonal, right (no chain on this side)'};
A.CLDLr = {'CL_','DLb','n','strength','N','carrier bottom to RLFAI node, right (chain-pull couple)'};
A.CUDHr = {'CU_','DHb','n','strength','N','carrier top to RUFAI node, right'};
A.BXFT = {'BX','FT','y','strength','N','damper node out-of-plane strut to the FH top'};
for k = 1:numel(sel), if isfield(A, sel{k}), x = [x; A.(sel{k})]; end, end %#ok<AGROW>
o.extraMembers = x; M = bfeModelR3(S, I.hpF, I.hpR, o);
j = strcmp(M.members.cls, 'carrier'); M.members.cls(j) = {'plate'}; M.members.tube(j) = {'A'};
M = bfeSplit(M, 'M1', 'M8', 'ME', [n.M1(1) n.M1(2) 300]);
if any(strcmp(sel, 'CEEC')), ce = n.CU + (n.CT - n.CU) * (460 - n.CU(3)) / (n.CT(3) - n.CU(3)); M = bfeSplit(M, 'CT', 'CU', 'CE', ce);
    M.members = [M.members; cell2table({'CE','EC','n','mount','N','cage front post (Z 460) to the engine rear boss, left only (the right side hits the engine)'}, 'VariableNames', M.members.Properties.VariableNames)]; end
M.members = [M.members; cell2table({'ME_','EA','n','plate','C','front boss gusset to the MH leg (stand-in)'; 'ME','EB','n','plate','C','front boss gusset to the MH leg (stand-in)'}, 'VariableNames', M.members.Properties.VariableNames)];
info = struct('sel', {sel});
end
