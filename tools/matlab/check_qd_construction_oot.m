function check_qd_construction_oot()
% CHECK_QD_CONSTRUCTION_OOT
% Two focused unit checks on the attitude math of the CURRENT
%   src/modules/src/controller/controller_oot.c  (controllerOutOfTree)
%
%   TEST 1 (construction):  qvrot(qd, [0 0 1]) == ut
%       -> verifies the desired-attitude quaternion qd is built correctly:
%          its body z-axis points along the desired thrust direction ut.
%          (The -imaginary sign flip = inverse of the ut->z helper quaternion,
%           which is what turns it into the z->ut desired attitude.)
%
%   TEST 2 (error equilibrium):  qe == identity  when  orientation == qd
%       -> the attitude-error quaternion must vanish at the desired attitude.
%          CURRENT code:  qe = qqmul(qinv(qd), orientation)     (line 277)
%          => identity at q==qd  (PASS).  The historical bug form
%             qe = qqmul(qd, orientation)  is shown alongside for contrast.
%
% Run:  >> check_qd_construction_oot
% Quaternion convention is [x y z w], Hamilton product (math3d.h).

clc;
fprintf('==============================================================\n');
fprintf(' controller_oot.c (current)  ---  qd construction & error eq.\n');
fprintf('==============================================================\n\n');

tol = 1e-5;
nPass = 0; nFail = 0;

% ----------------------------------------------------------------
% TEST 1: qvrot(qd,[0 0 1]) == ut   (qd construction)
% ----------------------------------------------------------------
fprintf('TEST 1  --  construction:  qvrot(qd,[0 0 1]) == ut\n');
fprintf('--------------------------------------------------------------\n');

% A spread of desired thrust directions (unit vectors), avoiding ut == -z
% which is the known degenerate case (cross -> 0 AND real -> 0).
dirs = [ 0  0  1;            % straight up (identity)
         0.5 0  0.8660;      % tilt about y
         0  0.5 0.8660;      % tilt about x
         0.3 -0.4 0.8660;    % mixed tilt
         0.7071 0 0.7071;    % 45 deg
         1  0  0;            % horizontal (90 deg)
        -0.5 0.5 0.7071];
dirs = dirs ./ vecnorm(dirs,2,2);

for i = 1:size(dirs,1)
    ut = dirs(i,:);
    qd = build_qd(ut);                  % firmware construction (lines 258-272)
    bodyz_world = qvrot(qd, [0 0 1]);    % where the body z-axis points
    e = norm(bodyz_world - ut);
    ok = e < tol;
    nPass = nPass + ok; nFail = nFail + ~ok;
    fprintf('  ut=[% .3f % .3f % .3f]  qvrot(qd,z)=[% .3f % .3f % .3f]  err=%.2e  %s\n', ...
            ut, bodyz_world, e, passfail(ok));
end

% Degenerate case: ut straight down -> cross==0 AND real=sqrt((1-1)/2)=0
% so qd=(0,0,0,0) -> qnormalize -> NaN.  (In the current code `real` is set
% outside the if, so unlike before this no longer falls back to identity.)
ut = [0 0 -1];
qd = build_qd(ut);
fprintf('  ut=[% .3f % .3f % .3f]  qd=[% .3f % .3f % .3f % .3f]  <- DEGENERATE\n', ...
        ut, qd);
fprintf('    NOTE: ut == -z gives cross=0 and real=0 -> qd=(0,0,0,0) -> NaN.\n');
fprintf('          With fu.z += m*g this only happens if the commanded force\n');
fprintf('          points straight down (large downward error); guard if needed.\n\n');

% ----------------------------------------------------------------
% TEST 2: qe == identity when orientation == qd  (error equilibrium)
% ----------------------------------------------------------------
fprintf('TEST 2  --  equilibrium:  qe == I  when  orientation == qd\n');
fprintf('--------------------------------------------------------------\n');

for i = 1:size(dirs,1)
    ut = dirs(i,:);
    qd = build_qd(ut);
    orientation = qd;                  % body is already AT the desired attitude

    qe_cur  = qnorm(qqmul(qinv(qd), orientation));   % CURRENT code (line 277)
    qe_old  = qnorm(qqmul(qd, orientation));         % historical bug form

    ang_cur = rad2deg(2*acos(min(1,abs(qe_cur(4))))); % distance from identity
    ang_old = rad2deg(2*acos(min(1,abs(qe_old(4)))));

    ok = ang_cur < 1e-3;               % current code MUST be identity
    nPass = nPass + ok; nFail = nFail + ~ok;

    fprintf('  ut=[% .2f % .2f % .2f] | current |qe| angle=%7.4f deg %s | (old buggy form=%6.2f deg)\n', ...
            ut, ang_cur, passfail(ok), ang_old);
end

% Bonus: away from the target the error must be a *restoring* rotation, i.e.
% -ROT_KP.*qlog(qe) should point so as to reduce the tilt. Quick sign check:
% perturb orientation by +d about x from qd and confirm qlog(qe)_x has the
% sign that the -Kp term opposes.
ut = [0.3 0.2 0.9330]; ut = ut/norm(ut);
qd = build_qd(ut);
dq = [sin(deg2rad(5)/2) 0 0 cos(deg2rad(5)/2)];   % +5 deg about x
orientation = qnorm(qqmul(qd, dq));               % qd then small +x rotation
qe = qnorm(qqmul(qinv(qd), orientation));
plog = qlog_oot(qe);
tau_p = -[95 95 95].*plog;                        % proportional torque
fprintf('\n  Restoring-sign check (orientation = qd + 5deg about x):\n');
fprintf('    qlog(qe)=[% .4f % .4f % .4f]  -> -Kp.*qlog(qe)=[% .3f % .3f % .3f]\n', plog, tau_p);
ok = tau_p(1) < 0;   % must push -x to undo the +x perturbation
nPass = nPass + ok; nFail = nFail + ~ok;
fprintf('    tau_x = %.3f  (expect < 0 to oppose +x tilt)  %s\n', tau_p(1), passfail(ok));

fprintf('\n');
fprintf('  Interpretation:\n');
fprintf('   - current  qe = qqmul(qinv(qd), orientation) -> 0 deg at q==qd\n');
fprintf('     => identity equilibrium at the desired attitude (PASS), and the\n');
fprintf('        -Kp.*qlog(qe) torque is restoring. The attitude loop converges.\n');
fprintf('   - old form qe = qqmul(qd, orientation)        -> nonzero at q==qd\n');
fprintf('     (shown only for contrast; it had no equilibrium at qd).\n\n');

% ----------------------------------------------------------------
fprintf('==============================================================\n');
fprintf(' RESULT:  %d passed, %d failed\n', nPass, nFail);
if nFail == 0
    fprintf(' qd construction correct AND error quaternion converges to qd.\n');
else
    fprintf(' see failures above.\n');
end
fprintf('==============================================================\n');
end

% ===================================================================
%   Firmware qd construction (controller_oot.c lines 258-272, current)
% ===================================================================
function qd = build_qd(ut)
ut    = ut / norm(ut);
z_vec = [0 0 1];
dotp  = dot(ut, z_vec);
crossv= cross(ut, z_vec);                % cross = ut x z
imaginary = [0 0 0];
if norm(crossv) > 1e-10
    imaginary = sqrt((1-dotp)/2) * (crossv/norm(crossv));
end
real_p = sqrt((1+dotp)/2);               % set OUTSIDE the if (current code)
qd = [-imaginary(1), -imaginary(2), -imaginary(3), real_p];   % -imaginary sign flip
n  = norm(qd);
if n > 0, qd = qd/n; end                 % (qnormalize; NaN if n==0, as in C)
end

% ===================================================================
%   quaternion helpers  [x y z w]  (math3d.h convention)
% ===================================================================
function r = qqmul(q, p)        % Hamilton product, exact math3d.h replica
x =  q(4)*p(1) + q(3)*p(2) - q(2)*p(3) + q(1)*p(4);
y = -q(3)*p(1) + q(4)*p(2) + q(1)*p(3) + q(2)*p(4);
z =  q(2)*p(1) - q(1)*p(2) + q(4)*p(3) + q(3)*p(4);
w = -q(1)*p(1) - q(2)*p(2) - q(3)*p(3) + q(4)*p(4);
r = [x, y, z, w];
end

function r = qinv(q),  r = [-q(1), -q(2), -q(3), q(4)]; end
function r = qnorm(q), r = q / norm(q); end

function vout = qvrot(q, v)     % rotate vector v by quaternion q -- EXACT math3d.h formula
qv = [q(1), q(2), q(3)];  w = q(4);
vout = 2*dot(qv,v)*qv + (w^2 - dot(qv,qv))*v + 2*w*cross(qv,v);
end

function v = qlog_oot(q)        % controller_oot.c qlog(): acos(w)*(v/|v|)
nv = sqrt(q(1)^2+q(2)^2+q(3)^2);
if nv == 0, v = [0,0,0]; return; end
v = acos(max(-1,min(1,q(4)))) * ([q(1),q(2),q(3)]/nv);
end

function s = passfail(ok), if ok, s='PASS'; else, s='FAIL'; end, end
