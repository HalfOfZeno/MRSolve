function names = transientStateNames(M)
%TRANSIENTSTATENAMES Names of the 28 states of the transient model.
names = {'X', 'Y', 'psi', 'u', 'v', 'r', 'z', 'phi', 'theta', 'zdot', 'phidot', 'thetadot', ...
    'omega_FL', 'omega_FR', 'omega_RL', 'omega_RR', 'Fy_FL', 'Fy_FR', 'Fy_RL', 'Fy_RR', ...
    'kappa_FL', 'kappa_FR', 'kappa_RL', 'kappa_RR', 'T_FL', 'T_FR', 'T_RL', 'T_RR'};
% 36-state model (car.transient.unsprungDof): unsprung heave per corner
if nargin >= 1 && isstruct(M) && isfield(M, 'nStates') && M.nStates >= 36
    names = [names, {'zu_FL', 'zu_FR', 'zu_RL', 'zu_RR', 'zudot_FL', 'zudot_FR', 'zudot_RL', 'zudot_RR'}];
end
end
