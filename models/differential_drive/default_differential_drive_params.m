function p = default_differential_drive_params()
%DEFAULT_DIFFERENTIAL_DRIVE_PARAMS Declared simulation chassis/slip parameters.

p.evidence_label = "SIMULATED";
p.parameter_status = "SIMULATED_DECLARED_V1";

p.mass = 20.0;
p.yaw_inertia = 0.8;
p.wheel_radius = 0.10;
p.track_width = 0.40;
p.wheel_inertia = 0.02;
p.wheel_damping = 0.01;
p.yaw_damping = 0.04;
p.rolling_resistance = 0.02;
p.gravity = 9.81;
p.drag_coefficient = 0.05;

p.slip_stiffness = 180.0;
p.mu_nominal = 0.80;
p.slip_velocity_floor = 0.05;
p.force_smoothing = 0.0;
p.slip_law = "main_linear_saturation";

p.initial_pose = [0.0; 0.0; 0.0];
p.initial_speed = 0.0;
p.initial_yaw_rate = 0.0;
p.initial_wheel_speed = [0.0; 0.0];
end
