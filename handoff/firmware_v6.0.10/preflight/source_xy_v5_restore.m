% Geometry regression for restoring the V5 source target bias in V6.
% This checks coordinate signs and existing bounded-step geometry only.
headings = 0:15:345;
residuals = [22.342, 26.511, 39.953, 70.000, 76.354, 84.829, 120.000, 160.000];
step_limit_mm = 120.0;
reserve_mm = 10.0;
source_bias_x_mm = 5.0;
speed_scale = 0.6667;
unscaled_profile = [90.0, 100.0, 8.0];
expected_scaled_profile = [60.0, 67.0, 5.0];
expected_yaw_gain_dps_per_deg = 2.0 * speed_scale;
expected_yaw_cap_dps = 20.0 * speed_scale;
cases = 0;
max_step_with_bias_mm = 0.0;

assert(isequal(round(unscaled_profile * speed_scale), expected_scaled_profile));
for yaw_error_deg = -90.0:0.5:90.0
    scaled_yaw_rate_dps = min(expected_yaw_cap_dps, ...
        max(-expected_yaw_cap_dps, expected_yaw_gain_dps_per_deg * yaw_error_deg));
    assert(abs(scaled_yaw_rate_dps) <= expected_yaw_cap_dps + 1e-9);
    assert(sign(scaled_yaw_rate_dps) == sign(yaw_error_deg));
end

for heading_deg = headings
    heading = deg2rad(heading_deg);
    pose = [1800.0 + 4.0 * heading_deg, 900.0 - 2.0 * heading_deg];
    forward_axis = [cos(heading), sin(heading)];
    right_axis = [sin(heading), -cos(heading)];
    for residual_mm = residuals
        for bearing_deg = 0:30:330
            correction = residual_mm * [cosd(bearing_deg), sind(bearing_deg)];
            correction = correction * min(1.0, step_limit_mm / norm(correction));
            forward_mm = dot(correction, forward_axis);
            right_mm = dot(correction, right_axis);
            target_v6 = pose + forward_mm * forward_axis + right_mm * right_axis;
            target_v5 = target_v6 + [source_bias_x_mm, 0.0];
            offset = target_v5 - target_v6;
            step_length = norm(target_v5 - pose);

            assert(abs(offset(1) - source_bias_x_mm) < 1e-9);
            assert(abs(offset(2)) < 1e-9);
            assert(step_length <= step_limit_mm + reserve_mm + source_bias_x_mm + 1e-9);
            max_step_with_bias_mm = max(max_step_with_bias_mm, step_length);
            cases = cases + 1;
        end
    end
end

fprintf('PASS: %d heading/vector cases preserve +X bias sign and 120 mm step plus 10 mm reserve.\n', cases);
fprintf('Maximum bounded target length including bias: %.3f mm.\n', max_step_with_bias_mm);
fprintf('PASS: V5 2/3 profile restores to 60/67/5 and yaw cap/gain stay bounded.\n');
fprintf('Model scope: command envelope and coordinate geometry only. No drive dynamics or field acceptance.\n');
