function ang = circleFallbackAngle(A, B, C)
%CIRCLEFALLBACKANGLE The angle that minimises |A*cos(a) + B*sin(a) - C|
%   when the loop cannot close (|C| > hypot(A, B)): the nearest-to-closure
%   pose, returned with converged = false exactly as the old iterative
%   solver's fallback was, so callers can still draw the over-articulated
%   linkage. Never a valid pose.
ang = atan2(B, A);
ang(C < 0) = ang(C < 0) + pi;
ang = mod(ang + pi, 2*pi) - pi;
end
