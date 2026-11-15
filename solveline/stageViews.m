function [fn, schema] = stageViews(stageName)
%STAGEVIEWS View-payload function of a solveline stage (Visualize solveline, dashboard milestone M0, 15 Nov 2026).
%
%   [fn, schema] = stageViews(stageName)   function handle V = fn(out) and the CURRENT view schema (integer), or [] / 0
%                                          when the stage has no view yet. A stored view with V.schema < schema is stale
%                                          (the view code changed; the output key did not): RunStore rebuilds it in
%                                          memory and runSolveline rewrites it.
%   names = stageViews()           cellstr of the stages that have one
%
% A view V is the stage output reshaped for the dashboard: plot-ready, small (DESIGN.md section 2.2: under ~5 MB),
% versioned by V.schema (an integer the page checks), and computed from out ONLY - no solver, scorer or file call, so
% it is cheap and deterministic. runSolveline writes it beside the cached output (<key>.view.mat, same key, so a
% cache hit carries its view); RunStore builds it in memory for a run made before the view existed.
reg = struct('score', {{@viewScore, 2}}, ...   % schema 2 (15 Nov 2026): per-course rows from the scorer's parallel vectors
    'monteCarlo', {{@viewMonteCarlo, 2}}, ...  % 15 Nov 2026: binned score distribution, factors, design points (2: .designText)
    'layoutMass', {{@viewLayoutMass, 1}}, ...  % 16 Nov 2026: stations, rules, half shafts, mass, the optimize proposal (M5)
    'sensitivities', {{@viewSensitivities, 1}});   % 16 Nov 2026: the dP/dx tornado (Robustness page tab)
if nargin == 0, fn = fieldnames(reg)'; return, end
name = char(stageName);
if isfield(reg, name), fn = reg.(name){1}; schema = reg.(name){2}; else, fn = []; schema = 0; end
end
