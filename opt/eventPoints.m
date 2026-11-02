function varargout = eventPoints(action, varargin)
%EVENTPOINTS Public door to the whole-car optimizer's points objective
% (opt/private/pointsContext.m, robustPoints.m) for scripts and other modules
% (2 Nov 2026, MR003).
%   ctx = eventPoints('context', car, opts)      -> pointsContext(car, opts)
%   [pts, info] = eventPoints('points', car, ctx) -> robustPoints(car, ctx)
switch lower(action)
    case 'context', varargout{1} = pointsContext(varargin{:});
    case 'points', [varargout{1:max(nargout, 1)}] = robustPoints(varargin{:});
    otherwise, error('eventPoints:action', 'action must be ''context'' or ''points''');
end
end
