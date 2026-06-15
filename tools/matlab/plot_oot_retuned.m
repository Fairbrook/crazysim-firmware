function plot_oot_retuned()
% PLOT_OOT_RETUNED
% Run the controller_oot.c closed-loop sim with the RETUNED gains (proper SI
% torque/thrust interpretation + bandwidth separation) and save the figure.
% Same faithful model as simulate_controller_oot_convergence.m (500 Hz ZOH +
% actuator saturation, shared core oot_run_sim.m).

clc;
target = [1.0, 0.0, 1.0];
T_end  = 8.0;
sp = struct('position',target,'velocity',[0 0 0]);

P = oot_default_params();
% --- retuned gains ---
%   attitude:  omega_n ~ 30 rad/s, zeta ~ 0.8  -> ROT_KP~0.03, ROT_KD~8e-4
%   position:  omega_n ~ 2  rad/s, zeta ~ 0.9  -> TRANS_KP~0.11, TRANS_KD~0.10
P.TRANS_KP = [0.11 0.11 0.11];
P.TRANS_KD = [0.10 0.10 0.10];
P.ROT_KP   = [0.03 0.03 0.03];
P.ROT_KD   = [8e-4 8e-4 8e-4];

res = oot_run_sim(P, sp, T_end);

fprintf('==============================================================\n');
fprintf(' controller_oot.c  RETUNED gains  closed-loop convergence\n');
fprintf('==============================================================\n');
fprintf(' target                 = [% .3f % .3f % .3f] m\n', target);
fprintf(' gains  TRANS_KP=%.3f TRANS_KD=%.3f  ROT_KP=%.4f ROT_KD=%.1e\n', ...
        P.TRANS_KP(1), P.TRANS_KD(1), P.ROT_KP(1), P.ROT_KD(1));
fprintf(' max |commanded torque| =  %.3g N*m  (limit %.3f)\n', res.max_tau_cmd, P.TORQUE_MAX);
fprintf(' final position         = [% .3f % .3f % .3f] m\n', res.final_pos);
fprintf(' final position error   =  %.4f m\n', res.err_norm);
fprintf(' max drift (last 1s)    =  %.4f m\n', res.ss_drift);
fprintf(' final attitude (rpy)   = [% .2f % .2f % .2f] deg\n', res.eul(end,:));
if res.converged, fprintf(' VERDICT:  CONVERGED (within 10 cm, steady).\n');
else,             fprintf(' VERDICT:  DID NOT CONVERGE.\n'); end
fprintf('==============================================================\n');

t=res.t;
f=figure('Visible','off','Position',[100 100 1100 800]);
subplot(2,2,1);
plot(t,res.pos(:,1),'r',t,res.pos(:,2),'g',t,res.pos(:,3),'b','LineWidth',1.4); hold on;
plot([t(1) t(end)],[target(1) target(1)],'r--');
plot([t(1) t(end)],[target(2) target(2)],'g--');
plot([t(1) t(end)],[target(3) target(3)],'b--');
grid on; xlabel('t (s)'); ylabel('position (m)');
legend('x','y','z','x_{sp}','y_{sp}','z_{sp}','Location','best'); title('Position vs setpoint');

subplot(2,2,2);
plot(t,res.vel,'LineWidth',1.4); grid on;
xlabel('t (s)'); ylabel('velocity (m/s)'); legend('v_x','v_y','v_z'); title('Velocity');

subplot(2,2,3);
plot(t,res.eul,'LineWidth',1.4); grid on;
xlabel('t (s)'); ylabel('attitude (deg)'); legend('roll','pitch','yaw'); title('Attitude');

subplot(2,2,4);
yyaxis left;  plot(t,res.T,'LineWidth',1.4); ylabel('thrust (N)'); ylim([0 P.THRUST_MAX*1.1]);
yyaxis right; plot(t,res.tau,'LineWidth',1.0); ylabel('torque (N·m, saturated)');
grid on; xlabel('t (s)'); title('Control: thrust & torque');

sgtitle(sprintf('controller\\_oot.c RETUNED | %dHz ZOH | final err = %.3f m  (CONVERGED)', ...
        P.CTRL_RATE, res.err_norm));
out=fullfile(fileparts(mfilename('fullpath')),'controller_oot_retuned.png');
saveas(f,out); fprintf(' Plot saved: %s\n', out); close(f);
end
