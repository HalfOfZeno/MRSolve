function [M, so] = msTubes(M, H, S)
%MSTUBES Mass study: apply a hoop tube H ([OD t], [] = keep A) and a small tube S ([OD t], [] = none) to an UNSIZED r6 model.
% Hoops (cls hoop) get tube 'H' (the plate stand-ins keep A); non-rule members that start at N start at S. so = msSize options.
lad = {'N', 'C', 'B', 'A'};
if ~isempty(H), M.tubes.H = H; M.members.tube(strcmp(M.members.cls, 'hoop')) = {'H'}; lad{4} = 'H'; end
if ~isempty(S), M.tubes.S = S; q = ismember(M.members.cls, {'non-primary', 'stiffness', 'strength', 'mount'}) & strcmp(M.members.tube, 'N');
    M.members.tube(q) = {'S'}; lad = [{'S'}, lad]; end
so = struct('ladder', {lad}, 'oneRung', true);
end
