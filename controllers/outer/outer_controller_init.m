function state = outer_controller_init(controller_id)
%OUTER_CONTROLLER_INIT State for all outer-loop controller variants.
state.controller_id = string(controller_id);
state.integral_wheel = [0.0; 0.0];
state.last_torque = [0.0; 0.0];
state.last_feasible_torque = [0.0; 0.0];
state.fallback_count = 0;
state.solve_count = 0;
end
