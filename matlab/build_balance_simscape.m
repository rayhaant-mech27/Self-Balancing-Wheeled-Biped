function mdl=build_balance_simscape()
% Equivalent constrained multibody plant for the fixed-height balance model.
% Pure rolling converts total wheel torque to axle force tau/r AND body torque
% -tau. Wheel spin inertia is included in the equivalent translating mass.
p=robot_parameters();c=design_balance_lqr(p);mdl='balance_simscape';
if bdIsLoaded(mdl),close_system(mdl,0);end
smnew(mdl);Simulink.BlockDiagram.deleteContents(mdl);load_system('sm_lib');load_system('nesl_utility');
cleanup=onCleanup(@() close_system(mdl,0));
root=fileparts(fileparts(mfilename('fullpath')));
mw=get_param(mdl,'ModelWorkspace');mw.assignin('p',p);mw.assignin('c',c);
set_param(mdl,'Solver','ode15s','StopTime','8','MaxStep','0.005','RelTol','1e-7',...
 'AbsTol','1e-8','SimMechanicsOpenEditorOnUpdate','off','ReturnWorkspaceOutputs','on');
add('sm_lib/Frames and Transforms/World Frame','World',[30 280 70 320]);
add('nesl_utility/Solver Configuration','Solver',[30 380 80 420]);
add('sm_lib/Utilities/Mechanism Configuration','Gravity',[30 470 80 510]);
set_param([mdl '/Gravity'],'GravityVector','[0 0 -p.g]');
link('World','one',1,'Solver','one',1);link('World','one',1,'Gravity','one',1);
add('sm_lib/Frames and Transforms/Rigid Transform','Forward_axis',[110 280 160 320]);
set_param([mdl '/Forward_axis'],'RotationMethod','RotationMatrix','RotationMatrix','[0 0 1;0 1 0;-1 0 0]');
link('World','one',1,'Forward_axis','LConn',1);
add('sm_lib/Joints/Prismatic Joint','Axle_translation',[220 280 280 340]);
set_param([mdl '/Axle_translation'],'TorqueActuationMode','InputTorque','SensePosition','on','SenseVelocity','on',...
 'DampingCoefficient','p.b','PositionTargetSpecify','on','VelocityTargetSpecify','on');
link('Forward_axis','RConn',1,'Axle_translation','LConn',1);
add('sm_lib/Body Elements/Brick Solid','Equivalent_wheel_mass',[340 390 410 440]);
set_param([mdl '/Equivalent_wheel_mass'],'BrickDimensions','[.03 .03 .20]','BasedOnType','Mass','Mass','p.Me-p.bodyMass','GraphicDiffuseColor','[.15 .18 .22]');
link('Axle_translation','RConn',1,'Equivalent_wheel_mass','one',1);
add('sm_lib/Frames and Transforms/Rigid Transform','Pitch_axis',[340 280 400 330]);
set_param([mdl '/Pitch_axis'],'RotationMethod','RotationMatrix','RotationMatrix','[0 1 0;0 0 1;1 0 0]');
link('Axle_translation','RConn',1,'Pitch_axis','LConn',1);
add('sm_lib/Joints/Revolute Joint','Body_pitch',[470 280 530 340]);
set_param([mdl '/Body_pitch'],'TorqueActuationMode','InputTorque','SensePosition','on','SenseVelocity','on',...
 'PositionTargetSpecify','on','PositionTargetValue','p.initialTilt','PositionTargetValueUnits','rad',...
 'VelocityTargetSpecify','on','DampingCoefficient','p.bPitch','DampingCoefficientUnits','N*m/(rad/s)');
link('Pitch_axis','RConn',1,'Body_pitch','LConn',1);
add('sm_lib/Frames and Transforms/Rigid Transform','COM_offset',[590 280 650 330]);
set_param([mdl '/COM_offset'],'TranslationMethod','Cartesian','TranslationCartesianOffset','[0 -p.l 0]');
link('Body_pitch','RConn',1,'COM_offset','LConn',1);
add('sm_lib/Body Elements/Brick Solid','Body_and_locked_legs',[710 280 790 350]);
set_param([mdl '/Body_and_locked_legs'],'BrickDimensions','[.12 .18 .20]','InertiaType','Custom',...
 'Mass','p.bodyMass','MomentsOfInertia','[p.J p.J p.J]','GraphicDiffuseColor','[.15 .48 .75]');
link('COM_offset','RConn',1,'Body_and_locked_legs','one',1);
jointNames={'Axle_translation','Axle_translation','Body_pitch','Body_pitch'};
units={'m','m/s','rad','rad/s'};
add('simulink/Signal Routing/Mux','State',[840 70 845 190]);set_param([mdl '/State'],'Inputs','4');
for k=1:4
 name=['Sense' num2str(k)];add('nesl_utility/PS-Simulink Converter',name,[680 20+45*k 735 45+45*k]);
 set_param([mdl '/' name],'Unit',units{k});link(jointNames{k},'RConn',2+mod(k-1,2),name,'one',1);
 add_line(mdl,[name '/1'],['State/' num2str(k)],'autorouting','on');
end
add('simulink/Discrete/Zero-Order Hold','Sample_200Hz',[900 90 960 130]);set_param([mdl '/Sample_200Hz'],'SampleTime','p.Ts');
add('simulink/Math Operations/Gain','LQR_gain',[1000 90 1080 130]);set_param([mdl '/LQR_gain'],'Gain','-c.K','Multiplication','Matrix(K*u)');
add('simulink/Discontinuities/Saturation','Torque_limit',[1130 90 1190 130]);set_param([mdl '/Torque_limit'],'UpperLimit','2*p.torqueLimit','LowerLimit','-2*p.torqueLimit');
add_line(mdl,'State/1','Sample_200Hz/1');add_line(mdl,'Sample_200Hz/1','LQR_gain/1');add_line(mdl,'LQR_gain/1','Torque_limit/1');
add('simulink/Math Operations/Gain','Wheel_force',[1050 200 1110 235]);set_param([mdl '/Wheel_force'],'Gain','1/p.radius');
add('simulink/Math Operations/Gain','Motor_reaction',[1050 270 1110 305]);set_param([mdl '/Motor_reaction'],'Gain','-1');
add('nesl_utility/Simulink-PS Converter','Force_PS',[900 205 950 235]);set_param([mdl '/Force_PS'],'Unit','N');
add('nesl_utility/Simulink-PS Converter','Torque_PS',[900 275 950 305]);set_param([mdl '/Torque_PS'],'Unit','N*m');
add_line(mdl,'Torque_limit/1','Wheel_force/1','autorouting','on');add_line(mdl,'Torque_limit/1','Motor_reaction/1','autorouting','on');
add_line(mdl,'Wheel_force/1','Force_PS/1','autorouting','on');add_line(mdl,'Motor_reaction/1','Torque_PS/1','autorouting','on');
link('Force_PS','one',1,'Axle_translation','LConn',2);link('Torque_PS','one',1,'Body_pitch','LConn',2);
add('simulink/Sinks/To Workspace','State_log',[900 440 990 480]);set_param([mdl '/State_log'],'VariableName','state_log','SaveFormat','Timeseries');add_line(mdl,'State/1','State_log/1','autorouting','on');
add('simulink/Sinks/To Workspace','Torque_log',[1130 440 1220 480]);set_param([mdl '/Torque_log'],'VariableName','torque_log','SaveFormat','Timeseries');add_line(mdl,'Torque_limit/1','Torque_log/1','autorouting','on');
annotation=Simulink.Annotation(mdl,['FIXED HEIGHT PURE ROLLING MODEL' newline 'CAD mass and pitch inertia; legs locked at 45 deg.' newline 'Axle force = total wheel torque/r. Body reaction = -total wheel torque.' newline 'Equivalent wheel mass includes spin inertia. No slip, flight or roll dynamics.']);
annotation.Position=[40 550];
save_system(mdl,fullfile(root,'matlab',[mdl '.slx']));
simout=sim(mdl);z=simout.state_log;u=simout.torque_log;
save(fullfile(root,'results','simscape_balance.mat'),'z','u');
ref=simulate_balance(p,c,'recovery');zi=interp1(z.Time,z.Data,ref.t);
err=max(abs(zi-ref.z),[],1);fprintf('SIMSCAPE agreement [x v theta omega]: %s\n',mat2str(err,5));
assert(err(1)<.003 && err(3)<deg2rad(.2),'Independent multibody agreement failed');
fid=fopen(fullfile(root,'results','simscape_comparison.json'),'w');fprintf(fid,'%s',jsonencode(struct('max_error_x_m',err(1),'max_error_v_m_s',err(2),'max_error_theta_rad',err(3),'max_error_omega_rad_s',err(4))));fclose(fid);
save_system(mdl);
    function add(lib,name,pos),add_block(lib,[mdl '/' name],'Position',pos);end
    function ph=port(name,side,i)
        ports=get_param([mdl '/' name],'PortHandles');
        if strcmp(side,'one'),arr=[ports.LConn ports.RConn];else,arr=ports.(side);end
        assert(numel(arr)>=i,'Port %s %s %d missing',name,side,i);ph=arr(i);
    end
    function link(a,sa,ia,b,sb,ib),add_line(mdl,port(a,sa,ia),port(b,sb,ib),'autorouting','on');end
end
