function study=run_balance_study()
root=fileparts(fileparts(mfilename('fullpath')));out=fullfile(root,'results');
p=robot_parameters();c=design_balance_lqr(p);names={'recovery','push','drive','open_loop'};
study=struct('parameters',p,'controller',c);
for i=1:numel(names)
 r=simulate_balance(p,c,names{i});study.(names{i})=r;
 tab=array2table([r.t,r.z,r.u,r.reference,r.pose,r.force],...
 'VariableNames',{'time_s','distance_m','speed_m_s','tilt_rad','tilt_rate_rad_s',...
 'left_torque_Nm','right_torque_Nm','distance_reference_m','speed_reference_m_s','yaw_rate_reference_rad_s',...
 'world_x_m','world_y_m','yaw_rad','yaw_rate_rad_s','push_N'});
 writetable(tab,fullfile(out,[names{i} '.csv']));
 fprintf('%s: %s\n',names{i},jsonencode(r.metrics));
end
assert(abs(study.recovery.metrics.final_tilt_deg)<.1 && abs(study.recovery.metrics.position_error_final_m)<.01,'Recovery failed');
assert(abs(study.push.metrics.final_tilt_deg)<.1,'Push recovery failed');
assert(study.drive.metrics.peak_tilt_deg<15 && abs(study.drive.metrics.position_error_final_m)<.03,'Drive failed');
% Time-step convergence with controller held at the original design gain.
p2=p;p2.integrationSubsteps=2;r2=simulate_balance(p2,c,'recovery');
err=max(abs(interp1(r2.t,r2.z,study.recovery.t)-study.recovery.z),[],'all');
study.convergence_max_state_difference=err;
% Sensitivity is evaluated with the SAME controller, not a redesigned gain.
cases=[.8 1 1;1.2 1 1;1 .8 1;1 1.2 1;1 1 .6];sens=[];
for i=1:size(cases,1)
 ps=p;ps.bodyMass=p.bodyMass*cases(i,1);ps.totalMass=ps.bodyMass+2*p.wheelMass;
 ps.Me=ps.totalMass+2*p.wheelInertia/p.radius^2;ps.l=p.l*cases(i,2);ps.torqueLimit=p.torqueLimit*cases(i,3);
 rr=simulate_balance(ps,c,'recovery');sens=[sens;cases(i,:),rr.metrics.final_tilt_deg,rr.metrics.peak_tilt_deg,rr.metrics.saturation_percent]; %#ok<AGROW>
end
writetable(array2table(sens,'VariableNames',{'body_mass_factor','com_height_factor','torque_limit_factor','final_tilt_deg','peak_tilt_deg','saturation_percent'}),fullfile(out,'sensitivity.csv'));
study.sensitivity=sens;
save(fullfile(out,'balance_study.mat'),'study');
metrics=struct();for i=1:numel(names),metrics.(names{i})=study.(names{i}).metrics;end
metrics.convergence_max_state_difference=err;metrics.closed_loop_poles_real=real(c.poles);metrics.closed_loop_poles_imag=imag(c.poles);metrics.K=c.K;
fid=fopen(fullfile(out,'balance_metrics.json'),'w');fprintf(fid,'%s',jsonencode(metrics,PrettyPrint=true));fclose(fid);
f=figure('Visible','off','Color','w','Position',[100 100 1100 760]);tiledlayout(2,2,'Padding','compact');
nexttile;plot(study.recovery.t,rad2deg(study.recovery.z(:,3)),'LineWidth',1.6);hold on;
plot(study.open_loop.t,rad2deg(study.open_loop.z(:,3)),'--','LineWidth',1.3);ylim([-10 45]);grid on;
xlabel('Time (s)');ylabel('COM tilt (deg)');legend('LQR feedback','No feedback','Location','best');title('5 degree release');
nexttile;r=study.push;plot(r.t,rad2deg(r.z(:,3)),'LineWidth',1.6);grid on;xlabel('Time (s)');ylabel('COM tilt (deg)');title('2 N push from 3.00 to 3.15 s');
nexttile;r=study.drive;plot(r.t,r.z(:,2),r.t,r.reference(:,2),'--','LineWidth',1.5);grid on;xlabel('Time (s)');ylabel('Speed (m/s)');legend('Actual','Command');title('Forward and reverse commands');
nexttile;plot(r.t,r.u,'LineWidth',1.3);hold on;yline(p.torqueLimit,':');yline(-p.torqueLimit,':');grid on;
xlabel('Time (s)');ylabel('Wheel torque (N m)');legend('Left','Right','Limits');title('Applied wheel torques');
exportgraphics(f,fullfile(out,'balance_results.png'),'Resolution',160);close(f);
end
