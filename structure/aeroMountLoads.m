function [F, info] = aeroMountLoads(car, FM, V_mps, F)
%AEROMOUNTLOADS Wing downforce and drag at speed V applied to the frame at the aero pickups (4 Nov 2026, MR005-F).
% Without this the frame model saw the downforce only as extra tyre load at the suspension pickups, balanced by fictitious
% body inertia (inertia relief); the wing mounts carried nothing.
%   Pickups (frameMacroModel load points, both sides): AFWU / AFWL front-wing upper / lower mount, ARWU / ARWL rear-wing
%   upper / lower mount. Wing aerodynamic centres from the CAD variables AFW_CX/CZ, ARW_CX/CZ (half-span at the mounts).
%   Loads: q = rho V^2 / 2; wing downforce = q ClA x (CoP share for the front wing, 1 - CoP for the rear) - the floor's share
%   is NOT removed, so the wing mounts are sized conservatively; wing drag = downforce / (L/D), L/D 3.5 (designAero's
%   typical FSAE multi-element package, Katz ch. 6-7). Downforce -Z, drag +X (rearward).
%   Each side's half-wing force at its centre W is reacted by its two mounts: a statically indeterminate pair, split by the
%   minimum-norm solution of force and pitch-moment balance in the XZ plane (the pylon/stay geometry CAD draws decides
%   the true split; this is the frame's design load, the mount brackets get T 8.3 on top).
%   [F, info] = aeroMountLoads(car, FM, V_mps, F)      F: nodes x 6 load matrix to add into (N, N mm)
if nargin < 4 || isempty(F), F = zeros(size(FM.X, 1), 6); end
info = struct('applied', false);
need = {'AFWU_L', 'AFWL_L', 'ARWU_L', 'ARWL_L'};
if ~all(isfield(FM.loadNode, need)) || V_mps <= 0, return, end
a = car.aero; rho = getfield_or(a, 'rho_air', 1.225); ClA = getfield_or(a, 'CL', 0) * getfield_or(a, 'A', 1);
cop = getfield_or(a, 'CoP_front_frac', 0.4); LD = getfield_or(a, 'wingLD', 3.5);
q = 0.5 * rho * V_mps^2;
wing = struct('F', {'AFW', 'ARW'}, 'L', {q * ClA * cop, q * ClA * (1 - cop)});
info = struct('applied', true, 'V_mps', V_mps, 'q_Pa', q, 'frontDownforce_N', wing(1).L, 'rearDownforce_N', wing(2).L, 'LD', LD);
V = FM.V;
for w = 1:2
    nm = wing(w).F; L = wing(w).L; f = [L / LD, 0, -L] / 2;            % per side
    for sd = {'_L', '_R'}
        nu = FM.loadNode.([nm 'U' sd{1}]); nl = FM.loadNode.([nm 'L' sd{1}]);
        Pu = FM.loadPoint.([nm 'U' sd{1}]); Pl = FM.loadPoint.([nm 'L' sd{1}]);
        W = [V.([nm '_CX']), Pu(2), V.([nm '_CZ'])];
        % unknowns [ux uz lx lz] = mount forces ON THE FRAME: ux + lx = fx, uz + lz = fz, and their moment about Pl equals the
        % wing load's: (Pu - Pl) x Fu = (W - Pl) x f (y component). Sign fixed 20 Nov 2026 (was -myW: the moment row treated
        % Fu as the reaction on the wing while the force rows treat it as the load on the frame; FE check runs\_dev\amr e041 V1).
        du = Pu - Pl; dw = W - Pl; myW = dw(3) * f(1) - dw(1) * f(3);
        A = [1 0 1 0; 0 1 0 1; du(3) -du(1) 0 0]; b = [f(1); f(3); myW];
        x = pinv(A) * b;
        Fu = [x(1) 0 x(2)]; Fl = [x(3) 0 x(4)];
        armU = Pu - FM.X(nu, :); armL = Pl - FM.X(nl, :);
        F(nu, 1:3) = F(nu, 1:3) + Fu; F(nu, 4:6) = F(nu, 4:6) + cross(armU, Fu);
        F(nl, 1:3) = F(nl, 1:3) + Fl; F(nl, 4:6) = F(nl, 4:6) + cross(armL, Fl);
    end
end
end
