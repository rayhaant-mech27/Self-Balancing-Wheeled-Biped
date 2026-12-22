function mdl=build_linkage_simscape()
% Independent closed-chain kinematic model using the exported CAD solids.
% Fixed chassis and zero gravity. Prescribed hip motion is NOT a balance test.
root=setup_project();rp=robot_parameters();p=rp.leg;
cad=jsondecode(fileread(fullfile(root,'cad','cad_parameters.json')));
mdl='linkage_simscape';if bdIsLoaded(mdl),close_system(mdl,0);end
smnew(mdl);Simulink.BlockDiagram.deleteContents(mdl);load_system('sm_lib');load_system('nesl_utility');
cleanup=onCleanup(@() close_system(mdl,0));
set_param(mdl,'Solver','ode15s','StopTime','6','MaxStep','.01','RelTol','1e-7','AbsTol','1e-8',...
 'SimMechanicsOpenEditorOnUpdate','off','ReturnWorkspaceOutputs','on','InitFcn','setup_project;');
add('sm_lib/Frames and Transforms/World Frame','World',[30 250 70 290]);
add('nesl_utility/Solver Configuration','Solver',[30 350 75 390]);
add('sm_lib/Utilities/Mechanism Configuration','Gravity',[30 420 75 460]);set_param([mdl '/Gravity'],'GravityVector','[0 0 0]');
link('World','one',1,'Solver','one',1);link('World','one',1,'Gravity','one',1);
transform('CAD_world',[0 0 0],[1 0 0;0 0 -1;0 1 0],[90 250 140 290]);link('World','one',1,'CAD_world','LConn',1);
joint('Hip',[180 245 240 300]);joint('Knee',[470 245 530 300]);
joint('Upper_tie_pivot',[180 480 240 535]);joint('Closing_pin',[480 480 540 535]);
set_param([mdl '/Hip'],'MotionActuationMode','InputMotion','TorqueActuationMode','ComputedTorque','SensePosition','on');
s=leg_fk(pi/4,p);aAD=-3*pi/4;aDE=atan2(s.E(2)-s.D(2),s.E(1)-s.D(1));aBC=atan2(s.C(2)-s.B(2),s.C(1)-s.B(1));
set_param([mdl '/Knee'],'SensePosition','on','PositionTargetSpecify','on','PositionTargetValue',num2str(rad2deg(aDE-aAD),17));
set_param([mdl '/Upper_tie_pivot'],'PositionTargetSpecify','on','PositionTargetValue',num2str(rad2deg(aBC),17));
link('CAD_world','RConn',1,'Hip','LConn',1);
transform('A_to_B',[p.B.' 0],eye(3),[95 480 145 525]);link('CAD_world','RConn',1,'A_to_B','LConn',1);link('A_to_B','RConn',1,'Upper_tie_pivot','LConn',1);
transform('Thigh_end',[p.AD 0 0],eye(3),[350 250 410 295]);link('Hip','RConn',1,'Thigh_end','LConn',1);link('Thigh_end','RConn',1,'Knee','LConn',1);
transform('Tie_end',[p.BC 0 0],eye(3),[350 480 410 525]);link('Upper_tie_pivot','RConn',1,'Tie_end','LConn',1);link('Tie_end','RConn',1,'Closing_pin','LConn',1);
transform('Lower_to_C',[-p.CD 0 0],eye(3),[610 420 670 470]);link('Knee','RConn',1,'Lower_to_C','LConn',1);link('Lower_to_C','RConn',1,'Closing_pin','RConn',1);
% Attach actual STEP geometry with the CAD inertia and local-frame transforms.
solid('Thigh_CAD',cad.items.AD_1,[300 125 380 185]);
transform('Thigh_CAD_frame',[0 0 0],diag([1 -1 -1]),[275 200 325 235]);link('Hip','RConn',1,'Thigh_CAD_frame','LConn',1);link('Thigh_CAD_frame','RConn',1,'Thigh_CAD','one',1);
solid('Tie_CAD',cad.items.CB_1,[300 600 380 660]);link('Upper_tie_pivot','RConn',1,'Tie_CAD','one',1);
solid('Lower_CAD',cad.items.CD_DE_1,[730 420 810 480]);
transform('Lower_CAD_frame',[-p.CD 0 0],diag([1 -1 -1]),[610 320 670 365]);link('Knee','RConn',1,'Lower_CAD_frame','LConn',1);link('Lower_CAD_frame','RConn',1,'Lower_CAD','one',1);
A=cad.points.A(:);D=cad.points.D(:);Rlower=[cos(aDE) -sin(aDE) 0;sin(aDE) cos(aDE) 0;0 0 1];
names={'Chassis_1','Actuator_1','Motor_v3_1','RCWheelandTire80mm_1'};
% jsondecode applies makeValidName, which removes spaces in wheel names.
fields=fieldnames(cad.items);wheel=fields{find(contains(fields,'Wheel') & endsWith(fields,'_1'),1)};
names{4}=wheel;
names{3}=fields{find(startsWith(fields,'Motor') & endsWith(fields,'_1'),1)};
for k=1:4
 item=cad.items.(names{k});base='World';Rbase=eye(3);origin=A;
 if k>=3,base='Knee';Rbase=Rlower;origin=D;end
 t=Rbase.'*(item.t(:)-origin);R=Rbase.'*item.R;
 tr=['CAD_frame_' num2str(k)];bo=['CAD_body_' num2str(k)];
 transform(tr,t,R,[850 100+100*k 910 145+100*k]);solid(bo,item,[970 100+100*k 1050 160+100*k]);
 if strcmp(base,'World'),link('CAD_world','RConn',1,tr,'LConn',1);else,link(base,'RConn',1,tr,'LConn',1);end
 link(tr,'RConn',1,bo,'one',1);
end
amp=deg2rad(18.5);freq=2*pi/6;ph=asin(1.5/18.5);
add('nesl_utility/Simulink-PS Converter','Hip_command_PS',[200 45 260 90]);
set_param([mdl '/Hip_command_PS'],'Unit','rad','FilteringAndDerivatives','provide','UdotUserProvided','2');
ampvals=[-amp,-amp*freq,amp*freq^2];phvals=[ph,ph+pi/2,ph];bias=[-pi/2-deg2rad(43.5),0,0];
for k=1:3
 name=['Command_' num2str(k)];add('simulink/Sources/Sine Wave',name,[30 15+50*k 90 45+50*k]);
 set_param([mdl '/' name],'Amplitude',num2str(ampvals(k),17),'Frequency',num2str(freq,17),'Phase',num2str(phvals(k),17),'Bias',num2str(bias(k),17));
 add_line(mdl,[name '/1'],['Hip_command_PS/' num2str(k)],'autorouting','on');
end
link('Hip_command_PS','one',1,'Hip','LConn',2);
add('simulink/Signal Routing/Mux','Joint_angles',[750 30 755 100]);set_param([mdl '/Joint_angles'],'Inputs','2');
for k=1:2
 joints={'Hip','Knee'};name=['Angle_sensor_' num2str(k)];
 add('nesl_utility/PS-Simulink Converter',name,[620 10+50*k 675 40+50*k]);set_param([mdl '/' name],'Unit','rad');
 link(joints{k},'RConn',2,name,'one',1);add_line(mdl,[name '/1'],['Joint_angles/' num2str(k)],'autorouting','on');
end
add('simulink/Sinks/To Workspace','Joint_log',[850 35 940 80]);set_param([mdl '/Joint_log'],'VariableName','joint_log','SaveFormat','Timeseries');add_line(mdl,'Joint_angles/1','Joint_log/1');
a=Simulink.Annotation(mdl,['CAD LINKAGE KINEMATICS' newline 'Fixed chassis. Prescribed hip motion. Zero gravity.' newline 'Closed four-bar loop with CAD masses and STEP geometry.' newline 'This model validates relative geometry, not balancing or lifting torque.']);a.Position=[100 720];
save_system(mdl,fullfile(root,'matlab',[mdl '.slx']));
so=sim(mdl);q=so.joint_log;err=zeros(numel(q.Time),1);E=zeros(numel(q.Time),2);
for k=1:numel(q.Time)
 qa=q.Data(k,1);qb=q.Data(k,2);actual=p.AD*[cos(qa);sin(qa)]+p.DE*[cos(qa+qb);sin(qa+qb)];
 expected=leg_fk(-pi/2-qa,p);err(k)=norm(actual-expected.E);E(k,:)=actual.';
end
fprintf('SIMSCAPE four-bar max wheel-position error = %.9g m\n',max(err));assert(max(err)<1e-5,'Four-bar geometry agreement failed');
save(fullfile(root,'results','simscape_linkage.mat'),'q','E','err');
fid=fopen(fullfile(root,'results','simscape_linkage_check.json'),'w');fprintf(fid,'%s',jsonencode(struct('max_wheel_position_error_m',max(err),'duration_s',q.Time(end))));fclose(fid);
save_system(mdl);
    function add(lib,name,pos),add_block(lib,[mdl '/' name],'Position',pos);end
    function joint(name,pos),add('sm_lib/Joints/Revolute Joint',name,pos);end
    function transform(name,t,R,pos)
        add('sm_lib/Frames and Transforms/Rigid Transform',name,pos);
        set_param([mdl '/' name],'TranslationMethod','Cartesian','TranslationCartesianOffset',mat2str(t(:).',17),...
        'RotationMethod','RotationMatrix','RotationMatrix',mat2str(R,17));
    end
    function solid(name,item,pos)
        add('sm_lib/Body Elements/File Solid',name,pos);I=item.inertia_local;
        set_param([mdl '/' name],'ExtGeomFileName',item.file,'InertiaType','Custom','Mass',num2str(item.mass,17),...
        'CenterOfMass',mat2str(item.com_local(:).',17),'MomentsOfInertia',mat2str(diag(I).',17),...
        'ProductsOfInertia',mat2str([I(2,3),I(1,3),I(1,2)],17),'GraphicDiffuseColor','[.3 .48 .62]');
    end
    function ph=port(name,side,i)
        ports=get_param([mdl '/' name],'PortHandles');if strcmp(side,'one'),arr=[ports.LConn ports.RConn];else,arr=ports.(side);end
        assert(numel(arr)>=i,'Port %s %s %d missing',name,side,i);ph=arr(i);
    end
    function link(a,sa,ia,b,sb,ib),add_line(mdl,port(a,sa,ia),port(b,sb,ib),'autorouting','on');end
end

