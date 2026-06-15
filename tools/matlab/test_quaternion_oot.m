function test_quaternion_oot()
% TEST_QUATERNION_OOT
% Validate the attitude / quaternion math of
%   src/modules/src/controller/controller_oot.c  (controllerOutOfTree)
% specifically lines ~242-283: the desired-attitude quaternion `qd`, the
% error quaternion `qe = qd (x) orientation`, the rotation-vector `qrv`,
% and the body torque `tau`.
%
% Strategy
% --------
%   1. firmware_attitude()  -- a BYTE-FOR-BYTE replica of the C math
%                              (same quaternion convention as math3d.h:
%                               q = [x y z w], qqmul = Hamilton product),
%                              including the known quirks.
%   2. Independent GROUND TRUTH using rotation matrices, so we can assert
%      what the quaternions are *supposed* to do, instead of just
%      re-running the same formula.
%   3. A battery of scenarios -> PASS/FAIL with tolerances.
%
% Run:  >> test_quaternion_oot
%
% The intent of the controller's `qd` is the desired attitude such that
% the body z-axis (thrust axis) points along the desired force direction
% `fu`. So the canonical property we test is:
%       qvrot(qd, [0 0 1]) == fu / |fu|     (control_direction)
%
% NOTE: the firmware feeds the RAW (un-normalised) `fu` into the dot/cross
% half-angle construction. That is only valid for unit vectors, so several
% checks below deliberately exercise that and report the consequence.

clc;
fprintf('==============================================================\n');
fprintf(' controller_oot.c  ---  quaternion / attitude validation\n');
fprintf('==============================================================\n\n');

tol = 1e-4;          % geometric tolerance (rad / unit-vector components)
nPass = 0; nFail = 0;

% Common gains/constants (controller_oot.c)
CF_MASS = 0.027; G = 9.81;

% ------------------------------------------------------------------ %
%  Scenario set: {name, orientation[xyzw], desired force fu, gyro rad/s}
% ------------------------------------------------------------------ %
S = {};
% 1) Level hover, level attitude, pure -? gravity-cancel force (fu ~ +z)
S{end+1} = mk('level hover (fu=+z, level)',        qeye(),                 [0 0 1],        [0 0 0]);
% 2) Force tilted 20deg about +x, level attitude
S{end+1} = mk('tilt 20deg about x (level att)',    qeye(),                 unit(rotx(20)*[0;0;1]), [0 0 0]);
% 3) Force tilted 35deg about +y, level attitude
S{end+1} = mk('tilt 35deg about y (level att)',    qeye(),                 unit(roty(35)*[0;0;1]), [0 0 0]);
% 4) Already-aligned: attitude already points at the desired force dir
fu4 = unit(rotx(25)*[0;0;1]);
S{end+1} = mk('aligned att == desired (expect 0 err)', desiredAtt(fu4),    fu4,            [0 0 0]);
% 5) Raw (un-normalised) physical fu at hover: (0,0,-m g). Exercises the
%    raw-fu issue: dot = fu.z = -0.265, real = sqrt((1-0.265)/2) etc.
S{end+1} = mk('raw physical hover fu=(0,0,-mg)',   qeye(),                 [0 0 -CF_MASS*G], [0 0 0]);
% 6) Large downward error -> fu.z < -1 -> sqrt of negative (NaN check)
S{end+1} = mk('fu.z < -1 (NaN guard test)',        qeye(),                 [0.2 0 -1.5],   [0 0 0]);
% 7) Big tilt that should trip the |qrv|>pi shortest-path flip
S{end+1} = mk('large error -> qrv>pi flip path',   rotq(roty(170)),        unit([0 0 1]),  [0 0 0]);
% 8) With body rate (gyro) -> exercises damping + gyroscopic torque term
S{end+1} = mk('with body rate (torque terms)',     qeye(),                 unit(rotx(15)*[0;0;1]), deg2rad([10 -5 3]));

for k = 1:numel(S)
    sc = S{k};
    fprintf('---- case %d: %s ----\n', k, sc.name);
    fw = firmware_attitude(sc.q, sc.fu, sc.omega);

    % --- report firmware intermediates ---
    pq('  fu            ', sc.fu);
    fprintf('  |fu|           = % .6f   (1.0 means already unit)\n', norm(sc.fu));
    pq('  qd  (xyzw)    ', fw.qd);
    fprintf('  |qd|           = % .6f   (1.0 == valid unit quaternion)\n', norm(fw.qd));
    pq('  qe  (xyzw)    ', fw.qe);
    fprintf('  qrv            = [% .4f % .4f % .4f]  |qrv|=% .4f\n', fw.qrv, norm(fw.qrv));
    pq('  tau (torque)  ', fw.tau);
    if fw.flipped, fprintf('  [shortest-path flip TRIGGERED]\n'); end

    % --- CHECK A: qd is a unit quaternion -------------------------------
    okA = abs(norm(fw.qd) - 1) < tol;
    [nPass,nFail] = report('A: qd is unit-norm', okA, nPass, nFail, ...
        sprintf('|qd|-1 = %.3e', norm(fw.qd)-1));

    % --- CHECK B: qd rotates body-z onto the desired force direction ----
    % (control_direction = fu/|fu|). This is the whole point of qd.
    if norm(fw.qd) > tol
        zb = qvrot(fw.qd, [0 0 1]);
        dir = unit(sc.fu);
        angErr = acos(max(-1,min(1, dot(zb, dir))));
        okB = angErr < 1e-3;
    else
        zb = [NaN NaN NaN]; angErr = NaN; okB = false;
    end
    [nPass,nFail] = report('B: qvrot(qd,z) aligns with fu/|fu|', okB, nPass, nFail, ...
        sprintf('angle(zb, dir) = %.4f rad', angErr));

    % --- CHECK C: NaN / finiteness --------------------------------------
    okC = all(isfinite([fw.qd fw.qe fw.qrv fw.tau]));
    [nPass,nFail] = report('C: all outputs finite (no NaN/Inf)', okC, nPass, nFail, '');

    % --- CHECK D: equilibrium -> zero error / zero torque ---------------
    % Only meaningful for the "aligned" case (#4): if the body attitude
    % already equals the desired attitude, the log-error and torque must
    % vanish.
    if k == 4
        okD = norm(qlog(fw.qe)) < 1e-3 && norm(fw.tau) < 1e-3;
        [nPass,nFail] = report('D: aligned -> qlog(qe)~0 and tau~0', okD, nPass, nFail, ...
            sprintf('|qlog(qe)|=%.3e  |tau|=%.3e', norm(qlog(fw.qe)), norm(fw.tau)));
    end

    % --- CHECK E: shortest-path flip self-consistency -------------------
    % When the flip triggers, the firmware negates qd but (due to a
    % shadowed local `qe`) does NOT recompute the qe used for the torque.
    % This check documents that inconsistency rather than asserting it.
    if fw.flipped
        qe_consistent = qnormalize(qqmul(fw.qd, sc.q));   % qe that *matches* the flipped qd
        drift = min(norm(qe_consistent - fw.qe), norm(qe_consistent + fw.qe));
        okE = drift < tol;
        [nPass,nFail] = report('E: qe matches the (flipped) qd used for torque', okE, nPass, nFail, ...
            sprintf('|qe_consistent - qe_used| = %.3e  (firmware bug if large)', drift));
    end

    fprintf('\n');
end

fprintf('==============================================================\n');
fprintf(' RESULT:  %d passed,  %d failed\n', nPass, nFail);
fprintf('==============================================================\n');
end

% ===================================================================== %
%  FIRMWARE REPLICA  (controller_oot.c lines ~242-283, attitude only)
% ===================================================================== %
function out = firmware_attitude(orientation, fu, omega)
% orientation, fu : as in firmware.  omega : body rates [rad/s].
CRAZYFLIE_INERTIA = [16.6e-6 0.83e-6 0.72e-6;
                     0.83e-6 16.6e-6 1.8e-6;
                     0.72e-6 1.8e-6  29.3e-6];
ROT_KP = [95 95 95];
ROT_KD = [40 40 40];
z_vec = [0 0 1];

dot_   = dot(fu, z_vec);            % vdot(fu, z_vec)   (RAW fu -> not unit)
cross_ = cross(fu, z_vec);          % vcross(fu, z_vec)
imaginary = [0 0 0];
if norm(cross_) ~= 0
    imaginary = sqrt((1 - dot_)/2) * (cross_ / norm(cross_));
end
real_ = sqrt((1 + dot_)/2);         % NaN here if dot_ < -1
qd = [-imaginary, real_];           % mkquat(-im.x,-im.y,-im.z, real)

qe = qqmul(qd, orientation);
qe = qnormalize(qe);

theta = 2 * acos(clampw(qe(4)));
% NOTE: sin(theta/2)->0 at theta->0 gives 0/0; firmware has the same hazard.
qrv = (theta / sin(theta/2)) * qe(1:3);

flipped = false;
if norm(qrv) > pi                   % vmag(qrv) > M_PI_F
    qd = qneg(qd);
    % --- firmware bug reproduced: the C code re-declares `struct quat qe`
    %     inside this block, so the OUTER qe (used below for the torque
    %     and for logging) is NOT updated. We leave qe unchanged to match.
    flipped = true;
end

% tau = -kp .* qlog(qe) - kd .* omega + omega x (I*omega)
tau = (-ROT_KP) .* qlog(qe) + (-ROT_KD) .* omega;
tau = tau + cross(omega, (CRAZYFLIE_INERTIA * omega(:))');

out.qd = qd; out.qe = qe; out.qrv = qrv; out.tau = tau; out.flipped = flipped;
end

% ===================================================================== %
%  quaternion helpers  --  [x y z w], matching math3d.h exactly
% ===================================================================== %
function r = qqmul(q, p)            % Hamilton product (math3d.h qqmul)
x =  q(4)*p(1) + q(3)*p(2) - q(2)*p(3) + q(1)*p(4);
y = -q(3)*p(1) + q(4)*p(2) + q(1)*p(3) + q(2)*p(4);
z =  q(2)*p(1) - q(1)*p(2) + q(4)*p(3) + q(3)*p(4);
w = -q(1)*p(1) - q(2)*p(2) - q(3)*p(3) + q(4)*p(4);
r = [x y z w];
end
function r = qinv(q),   r = [-q(1) -q(2) -q(3) q(4)]; end
function r = qneg(q),   r = -q; end
function r = qeye(),    r = [0 0 0 1]; end
function r = qnormalize(q), r = q / norm(q); end

function v = qvrot(q, v)            % rotate vector v by quaternion q (math3d.h)
qv = q(1:3); v = v(:)';
v = 2*dot(qv,v)*qv + (q(4)^2 - dot(qv,qv))*v + 2*q(4)*cross(qv,v);
end

function v = qlog(q)               % matches controller_oot.c qlog()
nv = norm(q(1:3));
if nv == 0, v = [0 0 0]; else, v = acos(clampw(q(4))) * (q(1:3)/nv); end
end

% ---- ground-truth helpers (independent of the firmware formula) ----
function q = desiredAtt(fu)        % unit quaternion s.t. qvrot(q,z)=unit(fu)
b = unit(fu); a = [0 0 1];
c = cross(a, b); d = dot(a, b);
if norm(c) < 1e-9
    if d > 0, q = qeye(); else, q = [1 0 0 0]; end   % aligned / anti-aligned
    return;
end
q = qnormalize([c, 1 + d]);        % standard a->b rotation, returns qvrot(q,a)=b
end
function q = rotq(R)               % rotation-matrix -> quaternion [x y z w]
w = sqrt(max(0,1+R(1,1)+R(2,2)+R(3,3)))/2;
x = sqrt(max(0,1+R(1,1)-R(2,2)-R(3,3)))/2;
y = sqrt(max(0,1-R(1,1)+R(2,2)-R(3,3)))/2;
z = sqrt(max(0,1-R(1,1)-R(2,2)+R(3,3)))/2;
x = copysign(x, R(3,2)-R(2,3)); y = copysign(y, R(1,3)-R(3,1)); z = copysign(z, R(2,1)-R(1,2));
q = qnormalize([x y z w]);
end
function R = rotx(deg), t=deg2rad(deg); R=[1 0 0;0 cos(t) -sin(t);0 sin(t) cos(t)]; end
function R = roty(deg), t=deg2rad(deg); R=[cos(t) 0 sin(t);0 1 0;-sin(t) 0 cos(t)]; end

% ---- misc ----
function u = unit(v), n = norm(v); if n==0, u = v(:)'; else, u = v(:)'/n; end; end
function w = clampw(w), w = max(-1, min(1, w)); end
function y = copysign(x, s), if s<0, y=-abs(x); else, y=abs(x); end; end

function s = mk(name, q, fu, omega)
s.name = name; s.q = q(:)'; s.fu = fu(:)'; s.omega = omega(:)';
end

function pq(label, v)
fprintf('%s = [', label);
fprintf('% .6f', v(1)); fprintf(' % .6f', v(2:end)); fprintf(']\n');
end

function [nPass,nFail] = report(name, ok, nPass, nFail, detail)
if ok
    fprintf('   [PASS] %s', name); nPass = nPass + 1;
else
    fprintf('   [FAIL] %s', name); nFail = nFail + 1;
end
if ~isempty(detail), fprintf('   (%s)', detail); end
fprintf('\n');
end
