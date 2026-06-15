function sweep_oot_gains()
% SWEEP_OOT_GAINS
% controller_oot.c does NOT converge with the firmware gains (the rotational
% loop chatters at the torque limit). This script quantifies WHY and finds a
% tuning that works, using the same faithful model as
% simulate_controller_oot_convergence.m (500 Hz ZOH + actuator saturation).
%
% Background (stability boundary):
%   The sampled rate-feedback term -ROT_KD.*omega gives an attitude pole at
%   -ROT_KD/I. Sampled at 500 Hz it is stable only while ROT_KD/I * dt_ctrl < ~2,
%   i.e.  ROT_KD < ~2*I/dt_ctrl = 2*16.6e-6/0.002 = 0.0166.  The firmware uses
%   ROT_KD = 40  ->  ~2400x past the limit  ->  bang-bang chatter (the plot you saw).
%
% Run:  >> sweep_oot_gains

clc;
target = [1.0, 0.0, 1.0];
T_end  = 8.0;
sp = struct('position',target,'velocity',[0 0 0]);
base = oot_default_params();

fprintf('==============================================================\n');
fprintf(' controller_oot.c  gain sweep   (target [%.1f %.1f %.1f], %ds)\n', target, T_end);
fprintf('==============================================================\n');
fprintf(' rotational sampled-stability limit: ROT_KD < ~%.4f (firmware=40)\n\n', ...
        2*base.I(1,1)*base.CTRL_RATE);

% -------- 1) Named configurations --------
cfgs = {};
cfgs{end+1} = mkcfg('firmware (as written)', base, 1,1,1,1);
cfgs{end+1} = mkcfg('rot x1e-2',             base, 1,1, 1e-2,1e-2);
cfgs{end+1} = mkcfg('rot x1e-3',             base, 1,1, 1e-3,1e-3);
cfgs{end+1} = mkcfg('rot x3e-4',             base, 1,1, 3e-4,3e-4);
cfgs{end+1} = mkcfg('trans x1e-2, rot x3e-4',base, 1e-2,1e-2, 3e-4,3e-4);

% A properly retuned set (independent P/D, not just a scale):
%   attitude:  omega_n~30 rad/s, zeta~0.8  -> ROT_KP~0.03, ROT_KD~8e-4
%   position:  omega_n~2  rad/s, zeta~0.9  -> TRANS_KP~0.11, TRANS_KD~0.10
ret = base;
ret.TRANS_KP=[0.11 0.11 0.11]; ret.TRANS_KD=[0.10 0.10 0.10];
ret.ROT_KP  =[0.03 0.03 0.03]; ret.ROT_KD  =[8e-4 8e-4 8e-4];
cfgs{end+1} = struct('name','RETUNED (independent P/D)','P',ret);

fprintf('%-28s %10s %9s %10s %8s\n','config','err(m)','drift(m)','maxTau','verdict');
fprintf('%s\n', repmat('-',1,70));
for i=1:numel(cfgs)
    r = oot_run_sim(cfgs{i}.P, sp, T_end);
    fprintf('%-28s %10.3f %9.4f %10.3g  %s\n', cfgs{i}.name, r.err_norm, ...
            r.ss_drift, r.max_tau_cmd, verdict(r));
end

% -------- 2) 1-D rotational scale sweep (find the boundary) --------
fprintf('\n rotational-gain scale sweep (TRANS fixed at firmware):\n');
fprintf('%10s %12s %10s %10s %8s\n','rot scale','ROT_KD','err(m)','drift(m)','verdict');
fprintf('%s\n', repmat('-',1,56));
for s = [1 1e-1 1e-2 3e-3 1e-3 3e-4 1e-4 3e-5]
    P=base; P.ROT_KP=base.ROT_KP*s; P.ROT_KD=base.ROT_KD*s;
    r=oot_run_sim(P,sp,T_end);
    fprintf('%10.0e %12.5f %10.3f %10.4f  %s\n', s, P.ROT_KD(1), r.err_norm, r.ss_drift, verdict(r));
end

fprintf('\n');
fprintf(' Takeaways:\n');
fprintf('  - Firmware gains: rotational loop is ~2400x past the sampled stability\n');
fprintf('    limit -> chatter -> tumble -> fall. Never converges.\n');
fprintf('  - Simply down-scaling the rotational gains stabilises attitude but the\n');
fprintf('    huge TRANS gains still command ~60g / extreme tilt; position needs\n');
fprintf('    retuning too.\n');
fprintf('  - The RETUNED set (independent P/D, proper bandwidth separation) is the\n');
fprintf('    one expected to converge to the target. Copy those gains into\n');
fprintf('    ootParams (or oot_default_params.m) to confirm in the full plot.\n');
fprintf('==============================================================\n');
end

function c = mkcfg(name, base, tkp, tkd, rkp, rkd)
P=base;
P.TRANS_KP=base.TRANS_KP*tkp; P.TRANS_KD=base.TRANS_KD*tkd;
P.ROT_KP=base.ROT_KP*rkp;     P.ROT_KD=base.ROT_KD*rkd;
c=struct('name',name,'P',P);
end

function s = verdict(r)
if r.diverged,      s='DIVERGED';
elseif r.converged, s='CONVERGED';
else,               s='no';
end
end
