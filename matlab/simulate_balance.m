function r=simulate_balance(p,c,scenario)
% Fixed-step RK4 nonlinear plant, 200 Hz sampled controller and actuator clamp.
% Yaw is a decoupled low-speed model. No roll dynamics or slip is represented.
if nargin<3,scenario='recovery';end
if ~isfield(p,'integrationSubsteps'),p.integrationSubsteps=1;end
T=8;if strcmp(scenario,'drive'),T=16;end
t=(0:p.Ts:T).';n=numel(t);z=zeros(n,4);z(1,3)=p.initialTilt;
u=zeros(n,2);desired=zeros(n,3);pose=zeros(n,4);force=zeros(n,1);raw=zeros(n,2);
sref=0;vref=0;rr=0;
for k=1:n-1
    target=0; rtarget=0;
    if strcmp(scenario,'drive')
        if t(k)>=2 && t(k)<7,target=.15;end
        if t(k)>=9 && t(k)<13,target=-.10;end
        if t(k)>=4 && t(k)<6,rtarget=.25;end
        if t(k)>=10 && t(k)<12,rtarget=-.25;end
    end
    % Slew limits avoid ideal discontinuous velocity commands.
    vref=vref+max(-.12*p.Ts,min(.12*p.Ts,target-vref));sref=sref+vref*p.Ts;
    rr=rr+max(-.30*p.Ts,min(.30*p.Ts,rtarget-rr));
    desired(k,:)=[sref,vref,rr];
    sumtau=-c.K*(z(k,:).'-[sref;vref;0;0]);
    diffTau=(2*p.radius/p.track)*(p.Jyaw*5*(rr-pose(k,4))+p.bYaw*pose(k,4));
    raw(k,:)=[(sumtau-diffTau)/2,(sumtau+diffTau)/2];
    u(k,:)=max(-p.torqueLimit,min(p.torqueLimit,raw(k,:)));
    if strcmp(scenario,'push') && t(k)>=3 && t(k)<3.15,force(k)=2;end
    if strcmp(scenario,'open_loop'),u(k,:)=0;raw(k,:)=0;end
    f=@(a) balance_rhs(a,sum(u(k,:)),p,force(k));
    zk=z(k,:).';h=p.Ts;
    dt=h/p.integrationSubsteps;
    for sub=1:p.integrationSubsteps
        k1=f(zk);k2=f(zk+dt*k1/2);k3=f(zk+dt*k2/2);k4=f(zk+dt*k3);
        zk=zk+dt*(k1+2*k2+2*k3+k4)/6;
    end
    z(k+1,:)=zk.';
    yawAcc=(p.track/(2*p.radius)*(u(k,2)-u(k,1))-p.bYaw*pose(k,4))/p.Jyaw;
    pose(k+1,4)=pose(k,4)+h*yawAcc;
    pose(k+1,3)=pose(k,3)+h*(pose(k,4)+pose(k+1,4))/2;
    speed=(z(k,2)+z(k+1,2))/2;psi=(pose(k,3)+pose(k+1,3))/2;
    pose(k+1,1:2)=pose(k,1:2)+h*speed*[cos(psi),sin(psi)];
    if any(~isfinite(z(k+1,:))) || abs(z(k+1,3))>deg2rad(45)
        t=t(1:k+1);z=z(1:k+1,:);u=u(1:k+1,:);desired=desired(1:k+1,:);pose=pose(1:k+1,:);raw=raw(1:k+1,:);force=force(1:k+1);break
    end
end
u(end,:)=u(end-1,:);desired(end,:)=desired(end-1,:);raw(end,:)=raw(end-1,:);
r=struct('t',t,'z',z,'u',u,'raw',raw,'reference',desired,'pose',pose,'force',force,'scenario',scenario);
r.metrics=struct('duration_s',t(end),'peak_tilt_deg',max(abs(rad2deg(z(:,3)))),...
 'final_tilt_deg',rad2deg(z(end,3)),'peak_wheel_torque_Nm',max(abs(u),[],'all'),...
 'saturation_percent',100*mean(any(abs(raw)>p.torqueLimit+1e-10,2)),...
 'position_error_final_m',z(end,1)-desired(end,1),'max_axle_travel_m',max(abs(z(:,1))),...
 'speed_rmse_m_s',sqrt(mean((z(:,2)-desired(:,2)).^2)));
idx=find(abs(rad2deg(z(:,3)))>=1,1,'last');
if isempty(idx),r.metrics.settling_to_1deg_s=0;elseif idx==numel(t),r.metrics.settling_to_1deg_s=NaN;else,r.metrics.settling_to_1deg_s=t(idx+1);end
end
