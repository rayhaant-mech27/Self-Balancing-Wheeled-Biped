function result=run_biped_demo(exportVideo)
% Start here: online controller and nonlinear plant + full CAD Simscape scene.
% exportVideo=true also saves a Mechanics Explorer AVI (may take longer).
if nargin<1,exportVideo=false;end
root=setup_project();model='biped_demo';
if ~isfile(fullfile(root,'matlab',[model '.slx'])),build_biped_demo;end
load_system(fullfile(root,'matlab',[model '.slx']));
set_param(model,'StopTime','48','SimMechanicsOpenEditorOnUpdate','on');
open_system(model);
% Open the visualization tab before running. In this installation a direct
% sim() on a newly loaded model did not attach the Mechanics Explorer tab.
set_param(model,'SimulationCommand','update');drawnow;
out=sim(model);result=out.mission_log;
assert(result.Time(end)>=47.99,'Mission did not complete');
y=result.Data;assert(all(isfinite(y),'all'),'Nonfinite results');
assert(max(abs(y(:,11)))<deg2rad(15),'Excessive tilt');
assert(min(y(:,10))<-.06 && max(y(:,10))>.08,'Forward/reverse not demonstrated');
assert(min(y(:,19))<-.2 && max(y(:,19))>.2,'Both steering directions not demonstrated');
assert(min(y(:,12))<deg2rad(26) && max(y(:,12))>deg2rad(61),'Height range not demonstrated');
assert(abs(y(end,12)-pi/4)<1e-8,'Mission did not return to neutral hip angle');
assert(abs(y(end,10))<.005 && abs(y(end,19))<.01 && abs(y(end,11))<deg2rad(.1),'Final settling check failed');
save(fullfile(root,'results','biped_demo.mat'),'result');
names={'hip_world_x_m','hip_world_y_m','hip_world_z_m','yaw_rad','cad_pitch_rad','hip_delta_rad','wheel_left_joint_rad','wheel_right_joint_rad',...
 'axle_distance_m','speed_m_s','COM_tilt_rad','hip_angle_rad','left_torque_Nm','right_torque_Nm','per_hip_torque_Nm','world_x_m','world_y_m','heading_rad','yaw_rate_rad_s','command_speed_m_s','command_yaw_rate_rad_s','stage'};
writetable(array2table([result.Time y],'VariableNames',[{'time_s'},names]),fullfile(root,'results','biped_demo.csv'));
metrics=struct('completed_seconds',result.Time(end),'max_tilt_deg',max(abs(rad2deg(y(:,11)))),...
 'min_speed_m_s',min(y(:,10)),'max_speed_m_s',max(y(:,10)),...
 'min_yaw_rate_rad_s',min(y(:,19)),'max_yaw_rate_rad_s',max(y(:,19)),...
 'min_hip_deg',min(rad2deg(y(:,12))),'max_hip_deg',max(rad2deg(y(:,12))),...
 'peak_hip_torque_Nm',max(abs(y(:,15))),'peak_wheel_torque_Nm',max(abs(y(:,13:14)),[],'all'));
fid=fopen(fullfile(root,'results','biped_demo_checks.json'),'w');fprintf(fid,'%s',jsonencode(metrics,PrettyPrint=true));fclose(fid);disp(metrics);
if exportVideo
 smwritevideo(model,fullfile(root,'videos','Biped_Simscape_Demo'),'VideoFormat','motion jpeg avi','FrameRate',25,'FrameSize',[1280 720]);
end
fprintf('BIPED_DEMO_PASS: use Play in Mechanics Explorer to watch the 48-second demonstration.\n');
end
