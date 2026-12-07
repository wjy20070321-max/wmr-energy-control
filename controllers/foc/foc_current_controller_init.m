function state = foc_current_controller_init()
%FOC_CURRENT_CONTROLLER_INIT Initialize discrete FOC controller state.

state.integrator = zeros(2, 1);
state.step_count = uint64(0);
end

