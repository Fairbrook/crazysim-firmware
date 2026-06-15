function res = oot_run_sim(P, sp, T_end)
% OOT_RUN_SIM  Core closed-loop simulator for controller_oot.c.
% Returns a struct of logs + verdict. No plotting (so it can be swept).
% Model: zero-order-hold controller at P.CTRL_RATE, actuator saturation,
% sub-stepped RK4 plant. See simulate_controller_oot_convergence.m for the
% physics/firmware-mapping notes. Quaternion convention [x y z w] (math3d.h).

dt_ctrl = 1/P.CTRL_RATE;
Nc = round(T_end*P.CTRL_RATE);

x = [0;0;0; 0;0;0; 0;0;0;1; 0;0;0];      % pos, vel, q[xyzw]=I, omega

t_log=zeros(Nc+1,1); pos_log=zeros(Nc+1,3); vel_log=zeros(Nc+1,3);
eul_log=zeros(Nc+1,3); T_log=zeros(Nc+1,1); tau_log=zeros(Nc+1,3);
tauRaw_log=zeros(Nc+1,1);

[T0,tau0,tr0]=oot_controller(x,sp,P);
t_log(1)=0; pos_log(1,:)=x(1:3)'; vel_log(1,:)=x(4:6)';
eul_log(1,:)=oot_quat2eul_deg(x(7:10)); T_log(1)=T0; tau_log(1,:)=tau0'; tauRaw_log(1)=tr0;

diverged=false;
for k=1:Nc
    [T,tau,tauRaw]=oot_controller(x,sp,P);
    h=dt_ctrl/P.N_SUB;
    for s=1:P.N_SUB
        k1=oot_plant(x,        T,tau,P);
        k2=oot_plant(x+h/2*k1, T,tau,P);
        k3=oot_plant(x+h/2*k2, T,tau,P);
        k4=oot_plant(x+h*k3,   T,tau,P);
        x=x+h/6*(k1+2*k2+2*k3+k4);
        x(7:10)=x(7:10)/norm(x(7:10));
    end
    t_log(k+1)=k*dt_ctrl; pos_log(k+1,:)=x(1:3)'; vel_log(k+1,:)=x(4:6)';
    eul_log(k+1,:)=oot_quat2eul_deg(x(7:10));
    T_log(k+1)=T; tau_log(k+1,:)=tau'; tauRaw_log(k+1)=tauRaw;
    if any(~isfinite(x)) || norm(x(1:3))>1e3
        idx=1:k+1; t_log=t_log(idx); pos_log=pos_log(idx,:); vel_log=vel_log(idx,:);
        eul_log=eul_log(idx,:); T_log=T_log(idx); tau_log=tau_log(idx,:); tauRaw_log=tauRaw_log(idx);
        diverged=true; break;
    end
end

final_pos=pos_log(end,:); err=final_pos-sp.position; err_norm=norm(err);
nlast=max(2,round(min(1.0,t_log(end))*P.CTRL_RATE));
ss=pos_log(end-nlast+1:end,:); ss_drift=max(max(ss,[],1)-min(ss,[],1));
converged = ~diverged && err_norm<0.10 && ss_drift<0.05 && all(isfinite(final_pos));

res=struct('t',t_log,'pos',pos_log,'vel',vel_log,'eul',eul_log, ...
           'T',T_log,'tau',tau_log,'tauRaw',tauRaw_log, ...
           'final_pos',final_pos,'err_norm',err_norm,'ss_drift',ss_drift, ...
           'max_tau_cmd',max(abs(tauRaw_log)),'diverged',diverged,'converged',converged);
end

% ===================================================================
function xdot = oot_plant(x, T, tau, P)
q=x(7:10)/norm(x(7:10)); omega=x(11:13);
R=oot_quat2rotm(q); e3=[0;0;1];
acc=(T*(R*e3))/P.m - P.g*e3;
qdot=0.5*oot_qqmul(q',[omega',0])';
omega_dot=P.I\(tau - cross(omega,P.I*omega));
xdot=[x(4:6); acc; qdot; omega_dot];
end

function [T, tau, tauRawMag] = oot_controller(x, sp, P)
pos=x(1:3)'; vel=x(4:6)'; orientation=(x(7:10)/norm(x(7:10)))'; omega=x(11:13)';
z_vec=[0,0,1];
posError=pos-sp.position; velError=vel-sp.velocity;
fu=(-P.TRANS_KP).*posError + (-P.TRANS_KD).*velError;
fu(3)=fu(3)+P.m*P.g;

ct=fu(3); ct=(ct*30000)/(P.m*P.g); ct=min(max(ct,0),P.UINT16_MAX);
T=ct/P.thrust_pwm_per_N; T=min(max(T,0),P.THRUST_MAX);

nfu=norm(fu); if nfu==0, nfu=eps; end
ut=fu/nfu; dotp=dot(ut,z_vec); crossv=cross(ut,z_vec);
imaginary=[0,0,0];
if norm(crossv)>1e-10, imaginary=sqrt((1-dotp)/2)*(crossv/norm(crossv)); end
real_p=sqrt((1+dotp)/2);
qd=[-imaginary(1),-imaginary(2),-imaginary(3),real_p]; qd=qd/norm(qd);

qe=oot_qqmul(oot_qinv(qd),orientation); qe=qe/norm(qe);
theta=2*acos(max(-1,min(1,qe(4))));
if theta~=0
    qrv=(theta/sin(theta/2))*qe(1:3);
    if norm(qrv)>pi
        qd=-qd; qe=oot_qqmul(oot_qinv(qd),orientation); qe=qe/norm(qe);
    end
end
omega_col=x(11:13); gyro=cross(omega_col,P.I*omega_col)';
tau_v=(-P.ROT_KP).*oot_qlog(qe) + (-P.ROT_KD).*omega + gyro;
tauRawMag=max(abs(tau_v));
tau=min(max(tau_v',-P.TORQUE_MAX),P.TORQUE_MAX);
end

% ----- quaternion / rotation helpers [x y z w] -----
function r=oot_qqmul(q,p)
x= q(4)*p(1)+q(3)*p(2)-q(2)*p(3)+q(1)*p(4);
y=-q(3)*p(1)+q(4)*p(2)+q(1)*p(3)+q(2)*p(4);
z= q(2)*p(1)-q(1)*p(2)+q(4)*p(3)+q(3)*p(4);
w=-q(1)*p(1)-q(2)*p(2)-q(3)*p(3)+q(4)*p(4);
r=[x,y,z,w];
end
function r=oot_qinv(q), r=[-q(1),-q(2),-q(3),q(4)]; end
function v=oot_qlog(q)
nv=sqrt(q(1)^2+q(2)^2+q(3)^2);
if nv==0, v=[0,0,0]; return; end
v=acos(max(-1,min(1,q(4))))*([q(1),q(2),q(3)]/nv);
end
function R=oot_quat2rotm(q)
x=q(1);y=q(2);z=q(3);w=q(4);
R=[1-2*(y^2+z^2),2*(x*y-z*w),2*(x*z+y*w);
   2*(x*y+z*w),1-2*(x^2+z^2),2*(y*z-x*w);
   2*(x*z-y*w),2*(y*z+x*w),1-2*(x^2+y^2)];
end
function rpy=oot_quat2eul_deg(q)
x=q(1);y=q(2);z=q(3);w=q(4);
roll=atan2(2*(w*x+y*z),1-2*(x^2+y^2));
sinp=max(-1,min(1,2*(w*y-z*x))); pitch=asin(sinp);
yaw=atan2(2*(w*z+x*y),1-2*(y^2+z^2));
rpy=rad2deg([roll,pitch,yaw]);
end
