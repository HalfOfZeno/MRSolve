function plotSweepMetrics(sweep, cornerLabel)
%PLOTSWEEPMETRICS Grid of all key outputs vs wheel travel for one corner's
%   sweep.
figure('Name', sprintf('%s sweep metrics', cornerLabel), 'Position', [100 100 1100 750]);
t = sweep.wheelTravel;

subplot(3,3,1); plot(t, sweep.camberDeg, 'LineWidth', 1.5); grid on;
xlabel('Wheel travel (mm)'); ylabel('Camber (deg, - = top in)'); title('Camber gain');

subplot(3,3,2); plot(t, sweep.toeDeg, 'LineWidth', 1.5); grid on;
xlabel('Wheel travel (mm)'); ylabel('Toe (deg, + = toe-out)'); title('Bump steer');

subplot(3,3,3); plot(t, sweep.casterDeg, 'LineWidth', 1.5); grid on;
xlabel('Wheel travel (mm)'); ylabel('Caster (deg)'); title('Caster vs travel');

subplot(3,3,4); plot(t, sweep.kpiDeg, 'LineWidth', 1.5); grid on;
xlabel('Wheel travel (mm)'); ylabel('KPI (deg, + = top in)'); title('Kingpin inclination');

subplot(3,3,5); plot(t, sweep.rcHeight, 'LineWidth', 1.5); grid on;
xlabel('Wheel travel (mm)'); ylabel('RC height (mm)'); title('Roll centre migration');

subplot(3,3,6); plot(t, sweep.scrubRadius, 'LineWidth', 1.5); grid on;
xlabel('Wheel travel (mm)'); ylabel('Scrub radius (mm, + = KP inboard)'); title('Scrub radius');

subplot(3,3,7); plot(t, sweep.casterTrail, 'LineWidth', 1.5); grid on;
xlabel('Wheel travel (mm)'); ylabel('Trail (mm)'); title('Mechanical trail');

subplot(3,3,8); plot(t, sweep.motionRatio, 'LineWidth', 1.5); grid on;
xlabel('Wheel travel (mm)'); ylabel('Motion ratio'); title('Damper motion ratio');

subplot(3,3,9);
stem(t, ~sweep.converged, 'filled'); grid on;
xlabel('Wheel travel (mm)'); ylabel('Flag'); title('Non-converged / singular steps'); ylim([-0.2 1.2]);

sgtitle(sprintf('%s - rigid kinematic sweep', cornerLabel));
end
