function P = oot_default_params()
% OOT_DEFAULT_PARAMS  Plant + controller parameters for the controller_oot.c
% closed-loop simulation. Edit the gains here (or override the returned struct
% after calling) to test different tunings.

% ---- Physical constants (firmware) ----
P.m  = 0.027;                 % CF_MASS  (platform_defaults.h)
P.g  = 9.81;                  % GRAVITY_MAGNITUDE (physicalConstants.h)
P.I  = [16.6e-6, 0.83e-6, 0.72e-6;     % CRAZYFLIE_INERTIA
        0.83e-6, 16.6e-6, 1.8e-6 ;
        0.72e-6, 1.8e-6 , 29.3e-6];
P.UINT16_MAX = 65535;
P.thrust_pwm_per_N = 30000/(P.m*P.g);            % 30000 == hover throttle

% ---- Sim / actuator model ----
P.CTRL_RATE  = 500;           % ATTITUDE_RATE (Hz), zero-order hold
P.N_SUB      = 20;            % plant sub-steps per control period
P.TORQUE_MAX = 0.03;          % |torque| per axis (N*m); inf = no saturation
P.THRUST_MAX = P.UINT16_MAX/P.thrust_pwm_per_N;  % ~0.578 N; firmware ceiling

% ---- Gains exactly as in controller_oot.c (retuned for SI force/torque) ----
P.TRANS_KP = [0.11, 0.11, 0.11];
P.TRANS_KD = [0.10, 0.10, 0.10];
P.ROT_KP   = [0.03, 0.03, 0.03];
P.ROT_KD   = [8e-4, 8e-4, 8e-4];
end
