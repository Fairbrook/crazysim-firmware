function validate_controller_oot()
% VALIDATE_CONTROLLER_OOT
% MATLAB replica of the ACTIVE (non-commented) math in
%   src/modules/src/controller/controller_oot.c  (controllerOutOfTree)
%
% Set your desired position (setpoint) and the other state/sensor inputs
% in the "USER INPUTS" block below, then run this file. It prints the
% intermediate translational control vector `fu` and the final
% `control_thrust` (control->thrustSi), exactly as the firmware computes it.
%
% Only the code OUTSIDE the big /* ... */ comment block is reproduced here,
% i.e. lines ~177-241 of controller_oot.c.

% ============================ USER INPUTS ============================
% ---- Setpoint (desired) ----
sp.position = [0.0, 0.0, 1.0];      % desired position  [x y z]  (m)
sp.velocity = [0.0, 0.0, 0.0];      % desired velocity  [x y z]  (m/s)

% ---- Current estimated state ----
st.position = [0.0, 0.0, 0.0];      % current position  [x y z]  (m)
st.velocity = [0.0, 0.0, 0.0];      % current velocity  [x y z]  (m/s)

% Current attitude quaternion [x y z w]  (state->attitudeQuaternion)
% Identity = level, no rotation.
st.attitudeQuaternion = [0.0, 0.0, 0.0, 1.0];

% ---- Gyro (deg/s) -> sensors->gyro. Only stored, not used for thrust,
%      but kept here for completeness. ----
gyro_deg = [0.0, 0.0, 0.0];         % [x y z]  (deg/s)

% ---- Constants (from firmware) ----
CF_MASS           = 0.027;          % platform_defaults.h
GRAVITY_MAGNITUDE = 9.81;           % physicalConstants.h
UINT16_MAX        = 65535;

% ---- Gains (controller_oot.c TRANS_KP_FIXED / TRANS_KD_FIXED) ----
TRANS_KP_FIXED = [16.0, 16.0, 12.0];
TRANS_KD_FIXED = [12.0, 12.0,  5.0];

% Toggle: the firmware uses z_q = mkquat(0,0,0,1), which is the IDENTITY
% quaternion (w=1), NOT the unit-z vector embedded as a pure quaternion.
% With the literal firmware value the rotated vector is (0,0,0) and the
% thrust divides by zero (see note printed below). Set USE_LITERAL_FIRMWARE
% = true to reproduce the firmware byte-for-byte, or false to use the
% physically-intended z_q = mkquat(0,0,1,0) (unit z as a pure quaternion).
USE_LITERAL_FIRMWARE = true;
% =====================================================================

% ---------- replica of the firmware math ----------
omega = deg2rad(gyro_deg); %#ok<NASGU>  % radians(sensors->gyro.*) - stored only

orientation = st.attitudeQuaternion;     % [x y z w]
z_vec = [0, 0, 1];

% posError = state.position - setpoint.position
posError = st.position - sp.position;
% velError = state.velocity - setpoint.velocity
velError = st.velocity - sp.velocity;

% fu = (-kp).*posError + (-kd).*velError       (veltmul = elementwise)
fu = (-TRANS_KP_FIXED) .* posError + (-TRANS_KD_FIXED) .* velError;
% fu.z -= CF_MASS * GRAVITY_MAGNITUDE
fu(3) = fu(3) - CF_MASS * GRAVITY_MAGNITUDE;

norm_trans_control = norm(fu);
if norm_trans_control ~= 0
    control_direction = fu / norm_trans_control; %#ok<NASGU>
else
    control_direction = [0, 0, 0]; %#ok<NASGU>
end

% z_q
if USE_LITERAL_FIRMWARE
    z_q = [0, 0, 0, 1];   % mkquat(0,0,0,1) -- identity quaternion (literal)
else
    z_q = [0, 0, 1, 0];   % unit-z as pure quaternion (likely intended)
end

% curr_thrust_force_vectorq = orientation * z_q * inv(orientation)
cq = qqmul(orientation, z_q);
cq = qqmul(cq, qinv(orientation));
curr_thrust_force_vector = cq(1:3);   % take x,y,z components

denom = dot(z_vec, curr_thrust_force_vector);
control_thrust = fu(3) / denom;       % Fu

% control_thrust = constrain(control_thrust, 0, UINT16_MAX)
control_thrust = min(max(control_thrust, 0), UINT16_MAX);

% ---------- report ----------
fprintf('--- Inputs ---\n');
fprintf('setpoint.position = [% .4f % .4f % .4f]\n', sp.position);
fprintf('state.position    = [% .4f % .4f % .4f]\n', st.position);
fprintf('posError          = [% .4f % .4f % .4f]\n', posError);
fprintf('velError          = [% .4f % .4f % .4f]\n', velError);
fprintf('orientation (xyzw)= [% .4f % .4f % .4f % .4f]\n', orientation);
fprintf('\n--- Outputs ---\n');
fprintf('fu                = [% .6f % .6f % .6f]\n', fu);
fprintf('|fu|              =  % .6f\n', norm_trans_control);
fprintf('curr_thrust_vec   = [% .6f % .6f % .6f]\n', curr_thrust_force_vector);
fprintf('dot(z,curr_vec)   =  % .6f\n', denom);
fprintf('control_thrust    =  % .6f   (control->thrustSi)\n', control_thrust);

if USE_LITERAL_FIRMWARE
    fprintf(['\nNOTE: with the literal firmware z_q = mkquat(0,0,0,1), the\n', ...
             'rotated vector is (0,0,0), so dot(z,curr_vec)=0 and the thrust\n', ...
             'divides by zero (Inf -> constrained). Set USE_LITERAL_FIRMWARE\n', ...
             '= false to use the intended z_q = mkquat(0,0,1,0).\n']);
end
end

% ----- quaternion helpers, [x y z w], matching math3d.h -----
function r = qqmul(q, p)
% Hamilton product, exact replica of math3d.h qqmul()
x =  q(4)*p(1) + q(3)*p(2) - q(2)*p(3) + q(1)*p(4);
y = -q(3)*p(1) + q(4)*p(2) + q(1)*p(3) + q(2)*p(4);
z =  q(2)*p(1) - q(1)*p(2) + q(4)*p(3) + q(3)*p(4);
w = -q(1)*p(1) - q(2)*p(2) - q(3)*p(3) + q(4)*p(4);
r = [x, y, z, w];
end

function r = qinv(q)
r = [-q(1), -q(2), -q(3), q(4)];
end
