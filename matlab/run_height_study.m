function r=run_height_study()
root=setup_project();p=robot_parameters();p.Ts=.01;qs=deg2rad(25:1:62);Ks=zeros(numel(qs),4);
for j=1:numel(qs)
 sh=shape_model(qs(j),p);pj=p;pj.l=sh.l;pj.J=sh.J;cj=design_balance_lqr(pj);Ks(j,:)=cj.K;
end
% At fixed shape, this multibody energy model must reduce to the earlier model.
sh=shape_model(pi/4,p);zz=[.01;.02;.03;.04];a=height_rhs([zz(1:2);zz(3)-sh.beta;zz(4)],.02,p,pi/4,0,0);
b=balance_rhs(zz,.02,p);assert(norm(a-b,inf)<1e-5,'Fixed-shape reduction failed');
Ts=.01;t=(0:Ts:28).';n=numel(t);z=zeros(n,4);z(1,3)=-sh.beta;
tau=zeros(n,1);hip=zeros(n,1);shape=zeros(n,6);tilt=zeros(n,1);
for k=1:n-1
 [q,dq,ddq]=height_command(t(k));sh=shape_model(q,p);gain=interp1(qs,Ks,q,'linear');
 tilt(k)=z(k,3)+sh.beta;
 err=[z(k,1);z(k,2);tilt(k);z(k,4)+sh.betaPrime*dq];
 tau(k)=max(-2*p.torqueLimit,min(2*p.torqueLimit,-gain*err));
 [d1,hip(k)]=height_rhs(z(k,:).',tau(k),p,q,dq,ddq);
 [q2,dq2,ddq2]=height_command(t(k)+Ts/2);[q3,dq3,ddq3]=height_command(t(k)+Ts);
 d2=height_rhs(z(k,:).'+Ts*d1/2,tau(k),p,q2,dq2,ddq2);
 d3=height_rhs(z(k,:).'+Ts*d2/2,tau(k),p,q2,dq2,ddq2);
 d4=height_rhs(z(k,:).'+Ts*d3,tau(k),p,q3,dq3,ddq3);
 z(k+1,:)=z(k,:)+Ts*(d1+2*d2+2*d3+d4).'/6;
 fk=leg_fk(q,p.leg);shape(k,:)=[q,dq,ddq,fk.height,sh.l,sh.J];
end
shape(end,:)=shape(end-1,:);lastShape=shape_model(shape(end,1),p);tilt(end)=z(end,3)+lastShape.beta;
tau(end)=tau(end-1);hip(end)=hip(end-1);
assert(max(abs(tilt))<deg2rad(10) && max(abs(z(:,1)))<.2,'Height balance test failed');
% Ground contact plausibility, from acceleration of the total COM. This does
% not model wheel contact compliance or slip; normal loads must stay positive.
com=zeros(n,2);
for k=1:n
 sh=shape_model(shape(k,1),p);phi=z(k,3);R=[cos(phi) sin(phi);-sin(phi) cos(phi)];
 body=R*sh.com;com(k,:)=[z(k,1),p.radius]+(p.bodyMass/p.totalMass)*body.';
end
accx=gradient(gradient(com(:,1),Ts),Ts);accz=gradient(gradient(com(:,2),Ts),Ts);
normal=p.totalMass*(p.g+accz);traction=p.totalMass*accx;
metrics=struct('max_COM_tilt_deg',max(abs(rad2deg(tilt))),'max_axle_drift_m',max(abs(z(:,1))),...
 'peak_per_hip_torque_Nm',max(abs(hip)),'peak_per_wheel_torque_Nm',max(abs(tau))/2,...
 'min_total_normal_force_N',min(normal(3:end-2)),'max_required_friction_ratio',max(abs(traction(3:end-2))./normal(3:end-2)),...
 'min_nominal_height_mm',min(shape(:,4))*1000,'max_nominal_height_mm',max(shape(:,4))*1000);
assert(metrics.min_total_normal_force_N>0,'Assumed contact is inconsistent');
r=struct('t',t,'z',z,'shape',shape,'tilt',tilt,'tau',tau,'hip',hip,'normal',normal,'metrics',metrics);
save(fullfile(root,'results','height_study.mat'),'r');
writetable(array2table([t,z,shape,tilt,tau,hip,normal],'VariableNames',{'time_s','distance_m','speed_m_s','chassis_pitch_rad','pitch_rate_rad_s','hip_rad','hip_rate_rad_s','hip_acc_rad_s2','nominal_height_m','COM_radius_m','body_pitch_inertia_kgm2','COM_tilt_rad','total_wheel_torque_Nm','per_hip_torque_Nm','total_normal_force_N'}),fullfile(root,'results','height_study.csv'));
fid=fopen(fullfile(root,'results','height_metrics.json'),'w');fprintf(fid,'%s',jsonencode(metrics,PrettyPrint=true));fclose(fid);disp(metrics);
f=figure('Visible','off','Color','w','Position',[50 50 1100 700]);tiledlayout(2,2);
nexttile;plot(t,shape(:,4)*1000,'LineWidth',1.6);ylabel('Nominal height (mm)');title('Prescribed symmetric hip motion');grid on;xlabel('Time (s)');
nexttile;plot(t,rad2deg(tilt),'LineWidth',1.6);ylabel('COM tilt (deg)');title('Scheduled LQR during height changes');grid on;xlabel('Time (s)');
nexttile;plot(t,hip,'LineWidth',1.6);ylabel('Per-hip torque (N m)');title('Ideal actuator torque requirement');grid on;xlabel('Time (s)');
nexttile;plot(t,z(:,1)*1000,'LineWidth',1.6);ylabel('Axle drift (mm)');title('Position regulation');grid on;xlabel('Time (s)');
exportgraphics(f,fullfile(root,'results','height_results.png'),'Resolution',160);close(f);
end
