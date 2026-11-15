function fn = stageViews(stageName)
%STAGEVIEWS View-payload function of a solveline stage (Visualize solveline, dashboard milestone M0, 15 Nov 2026).
%
%   fn = stageViews(stageName)     function handle V = fn(out), or [] when the stage has no view yet
%   names = stageViews()           cellstr of the stages that have one
%
% A view V is the stage output reshaped for the dashboard: plot-ready, small (DESIGN.md section 2.2: under ~5 MB),
% versioned by V.schema (an integer the page checks), and computed from out ONLY - no solver, scorer or file call, so
% it is cheap and deterministic. runSolveline writes it beside the cached output (<key>.view.mat, same key, so a
% cache hit carries its view); RunStore builds it in memory for a run made before the view existed.
reg = struct('score', @viewScore);
if nargin == 0, fn = fieldnames(reg)'; return, end
name = char(stageName);
if isfield(reg, name), fn = reg.(name); else, fn = []; end
end
