function plot_telemetry(res, event_name)
%PLOT_TELEMETRY Distance-based telemetry traces for one lap_sim result.
if nargin < 2, event_name = ''; end

figure('Name', ['Telemetry - ' event_name], 'Color', 'w');

subplot(3,2,1)
plot(res.s, res.V*3.6, 'LineWidth', 1.3); grid on
xlabel('Distance [m]'); ylabel('Speed [km/h]'); title('Speed vs Distance')

subplot(3,2,2)
plot(res.s, res.lat_g, 'LineWidth', 1.1); hold on
plot(res.s, res.long_g, 'LineWidth', 1.1); grid on
legend('Lateral g', 'Longitudinal g', 'Location', 'best')
xlabel('Distance [m]'); ylabel('g'); title('Acceleration')

subplot(3,2,3)
plot(res.s, res.throttle*100, 'LineWidth', 1.1); hold on
plot(res.s, res.brake*100, 'LineWidth', 1.1); grid on
legend('Throttle %', 'Brake %', 'Location', 'best')
xlabel('Distance [m]'); ylabel('%'); title('Driver Inputs (proxy)')

subplot(3,2,4)
plot(res.s, res.rpm, 'LineWidth', 1.1); grid on
xlabel('Distance [m]'); ylabel('Engine RPM'); title('Engine Speed')

subplot(3,2,5)
stairs(res.s, res.gear, 'LineWidth', 1.3); grid on
xlabel('Distance [m]'); ylabel('Gear'); title('Gear Selection')
ylim([0.5, max(res.gear)+0.5])

subplot(3,2,6)
plot(res.s, res.Fz_front, 'LineWidth', 1.1); hold on
plot(res.s, res.Fz_rear, 'LineWidth', 1.1); grid on
legend('Front axle Fz', 'Rear axle Fz', 'Location', 'best')
xlabel('Distance [m]'); ylabel('N'); title('Axle Vertical Load')

sgtitle(sprintf('%s -- Lap Time: %.3f s, Top Speed: %.1f km/h', ...
    event_name, res.lap_time, res.top_speed*3.6));

end
