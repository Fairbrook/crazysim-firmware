function simulate_controller_oot_convergence()
% SIMULATE_CONTROLLER_OOT_CONVERGENCE
% Closed-loop 6-DOF simulation of controller_oot.c (controllerOutOfTree):
% does it drive the Crazyflie from the origin to a desired position and STAY?
%
% Faithful firmware model (see oot_run_sim.m for the math):
%   - controller as ZERO-ORDER HOLD at ATTITUDE_RATE (500 Hz) -> rate feedback
%     is SAMPLED, not continuous;
%   - torque/thrust SATURATED to physical actuator limits (power_distribution);
%   - non-stiff sub-stepped RK4 plant.
% A naive continuous, unsaturated model EXPLODES because ROT_KD=40 with
% I~1.7e-5 puts the rate pole at -2.4e6 /s and commands ~40 N*m vs the CF's
% ~0.01-0.03 N*m. So this model is the honest one.
%
% Edit the target / gains below, then run:  >> simulate_controller_oot_convergence
% (writes controller_oot_convergence.png next to this file)

clc;
% ===================== SETTINGS =====================
target = [1.0, 0.0, 1.0];     % desired position [x y z] (m)
T_end  = 8.0;                 % sim duration (s)

P  = oot_default_params();    % firmware gains by default (edit there to retune)
sp = struct('position',target,'velocity',[0 0 0]);
% ====================================================

res = oot_run_sim(P, sp, T_end);

% ===================== REPORT =====================
fprintf('==============================================================\n');
fprintf(' controller_oot.c  closed-loop convergence (sampled + saturated)\n');
fprintf('==============================================================\n');
fprintf(' target                 = [% .3f % .3f % .3f] m\n', target);
fprintf(' control rate           =  %d Hz (zero-order hold)\n', P.CTRL_RATE);
fprintf(' torque saturation      =  %s N*m/axis\n', satstr(P.TORQUE_MAX));
fprintf(' thrust saturation      =  %.3f N (~%.1fx hover)\n', P.THRUST_MAX, P.THRUST_MAX/(P.m*P.g));
fprintf(' max |commanded torque| =  %.3g N*m (pre-saturation)\n', res.max_tau_cmd);
fprintf('--------------------------------------------------------------\n');
fprintf(' final position         = [% .3f % .3f % .3f] m\n', res.final_pos);
fprintf(' final position error   =  %.4f m\n', res.err_norm);
fprintf(' max drift (last 1s)    =  %.4f m\n', res.ss_drift);
fprintf(' final velocity         = [% .3f % .3f % .3f] m/s\n', res.vel(end,:));
fprintf(' final attitude (rpy)   = [% .2f % .2f % .2f] deg\n', res.eul(end,:));
fprintf('--------------------------------------------------------------\n');
if res.diverged, fprintf(' ** state diverged (stopped early) **\n'); end
if res.converged, fprintf(' VERDICT:  CONVERGED (within 10 cm, steady).\n');
else,             fprintf(' VERDICT:  DID NOT CONVERGE.\n'); end
fprintf('==============================================================\n');

% ===================== PLOTS =====================
t=res.t;
f=figure('Visible','off','Position',[100 100 1100 800]);
subplot(2,2,1);
plot(t,res.pos(:,1),'r',t,res.pos(:,2),'g',t,res.pos(:,3),'b','LineWidth',1.2); hold on;
plot([t(1) t(end)],[target(1) target(1)],'r--');
plot([t(1) t(end)],[target(2) target(2)],'g--');
plot([t(1) t(end)],[target(3) target(3)],'b--');
grid on; xlabel('t (s)'); ylabel('position (m)');
legend('x','y','z','x_{sp}','y_{sp}','z_{sp}','Location','best'); title('Position vs setpoint');

subplot(2,2,2);
plot(t,res.vel,'LineWidth',1.2); grid on;
xlabel('t (s)'); ylabel('velocity (m/s)'); legend('v_x','v_y','v_z'); title('Velocity');

subplot(2,2,3);
plot(t,res.eul,'LineWidth',1.2); grid on;
xlabel('t (s)'); ylabel('attitude (deg)'); legend('roll','pitch','yaw'); title('Attitude');

subplot(2,2,4);
yyaxis left;  plot(t,res.T,'LineWidth',1.2); ylabel('thrust (N)'); ylim([0 P.THRUST_MAX*1.1]);
yyaxis right; plot(t,res.tau,'LineWidth',1.0); ylabel('torque (N·m, saturated)');
grid on; xlabel('t (s)'); title('Control: thrust & (saturated) torque');

sgtitle(sprintf('controller\\_oot.c | %dHz ZOH | \\tau_{max}=%s | final err = %.3f m', ...
        P.CTRL_RATE, satstr(P.TORQUE_MAX), res.err_norm));
out=fullfile(fileparts(mfilename('fullpath')),'controller_oot_convergence.png');
saveas(f,out); fprintf(' Plot saved: %s\n', out); close(f);
end

function s=satstr(v), if isinf(v), s='inf (off)'; else, s=sprintf('%.3f',v); end, end
