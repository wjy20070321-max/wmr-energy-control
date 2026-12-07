function x0 = coupled_plant_initial_state(p)
%COUPLED_PLANT_INITIAL_STATE Initial state for the unified plant.

layout = coupled_plant_state_layout();
x0 = zeros(layout.n_states, 1);
x0(layout.soc) = p.battery.soc0;
x0(layout.vp) = p.battery.vp0;
x0(layout.vdc) = p.battery.vdc0;
x0(layout.id_l) = p.motor.id0;
x0(layout.iq_l) = p.motor.iq0;
x0(layout.theta_l) = p.motor.theta_e0;
x0(layout.id_r) = p.motor.id0;
x0(layout.iq_r) = p.motor.iq0;
x0(layout.theta_r) = p.motor.theta_e0;
x0(layout.X:layout.psi) = p.chassis.initial_pose;
x0(layout.v) = p.chassis.initial_speed;
x0(layout.yaw_rate) = p.chassis.initial_yaw_rate;
x0(layout.omega_l:layout.omega_r) = p.chassis.initial_wheel_speed;
end

