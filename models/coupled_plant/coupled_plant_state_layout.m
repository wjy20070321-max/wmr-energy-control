function layout = coupled_plant_state_layout()
%COUPLED_PLANT_STATE_LAYOUT Index map for the unified 16-state plant.

layout.soc = 1;
layout.vp = 2;
layout.vdc = 3;
layout.id_l = 4;
layout.iq_l = 5;
layout.theta_l = 6;
layout.id_r = 7;
layout.iq_r = 8;
layout.theta_r = 9;
layout.X = 10;
layout.Y = 11;
layout.psi = 12;
layout.v = 13;
layout.yaw_rate = 14;
layout.omega_l = 15;
layout.omega_r = 16;
layout.n_states = 16;
end

