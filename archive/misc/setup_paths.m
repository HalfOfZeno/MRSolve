function setup_paths()
%SETUP_PATHS Add every FSAE_LTS subfolder to the MATLAB path.
% Call this once per session (main_FSAE_LTS.m does it automatically).
root = fileparts(mfilename('fullpath'));
addpath(root);
addpath(fullfile(root, 'vehicle'));
addpath(fullfile(root, 'engine'));
addpath(fullfile(root, 'driveline'));
addpath(fullfile(root, 'aero'));
addpath(fullfile(root, 'tires'));
addpath(fullfile(root, 'track'));
addpath(fullfile(root, 'sim'));
addpath(fullfile(root, 'postprocess'));
addpath(fullfile(root, 'gui'));
end
