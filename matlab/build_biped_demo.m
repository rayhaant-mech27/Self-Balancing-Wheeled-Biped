function mdl=build_biped_demo()
% Integrated online reduced-order control + articulated Simscape CAD scene.
% Pose actuation is intentional. No ground-contact forces feed the controller.
root=setup_project();[p,cad]=demo_parameters();
mdl='biped_demo';if bdIsLoaded(mdl),close_system(mdl,0);end
smnew(mdl);Simulink.BlockDiagram.deleteContents(mdl);load_system('sm_lib');load_system('nesl_utility');
set_param(mdl,'Solver','ode15s','StopTime','48','MaxStep','.02','RelTol','1e-5','AbsTol','1e-6',...
 'SimMechanicsOpenEditorOnUpdate','on','ReturnWorkspaceOutputs','on','InitFcn','setup_project;');
add('sm_lib/Frames and Transforms/World Frame','World',[30 300 70 340]);
add('nesl_utility/Solver Configuration','Solver',[30 380 70 420]);
add('sm_lib/Utilities/Mechanism Configuration','Gravity',[30 460 70 500]);set_param([mdl '/Gravity'],'GravityVector','[0 0 -9.80665]');
link('World','one',1,'Solver','one',1);link('World','one',1,'Gravity','one',1);
add('simulink/User-Defined Functions/Level-2 MATLAB S-Function','Online_balance_and_mission',[30 35 250 90]);set_param([mdl '/Online_balance_and_mission'],'FunctionName','mission_sfun');
add('simulink/Signal Routing/Demux','Pose_and_evidence',[300 20 305 250]);set_param([mdl '/Pose_and_evidence'],'Outputs','22');add_line(mdl,'Online_balance_and_mission/1','Pose_and_evidence/1');
add('simulink/Sinks/To Workspace','Mission_log',[350 30 470 70]);set_param([mdl '/Mission_log'],'VariableName','mission_log','SaveFormat','Timeseries');add_line(mdl,'Online_balance_and_mission/1','Mission_log/1');
% Three translations, each followed by the inverse axis orientation.
Rs={ [0 0 1;0 1 0;-1 0 0], [1 0 0;0 0 1;0 -1 0],eye(3)};
parent='World';side='one';
for j=1:3
 pre=['Axis_' num2str(j)];joint=['Position_' num2str(j)];post=['Axis_reset_' num2str(j)];
 transform(pre,[0 0 0],Rs{j},[130+230*(j-1) 300 180+230*(j-1) 340]);link(parent,side,1,pre,'LConn',1);
 driven(joint,'Prismatic Joint',j,'m',[195+230*(j-1) 300 255+230*(j-1) 345]);link(pre,'RConn',1,joint,'LConn',1);
 transform(post,[0 0 0],Rs{j}.',[270+230*(j-1) 300 320+230*(j-1) 340]);link(joint,'RConn',1,post,'LConn',1);parent=post;side='RConn';
end
driven('Heading','Revolute Joint',4,'rad',[870 300 930 345]);link(parent,side,1,'Heading','LConn',1);
transform('CAD_axes',[0 0 0],[1 0 0;0 0 -1;0 1 0],[960 300 1010 345]);link('Heading','RConn',1,'CAD_axes','LConn',1);
driven('Chassis_pitch','Revolute Joint',5,'rad',[1050 300 1110 345]);link('CAD_axes','RConn',1,'Chassis_pitch','LConn',1);
H=[cad.points.A(1:2);-.00013];fields=fieldnames(cad.items);
for j=1:numel(fields)
 if startsWith(fields{j},'Chassis') || startsWith(fields{j},'Actuator')
  attach(['Fixed_' num2str(j)],cad.items.(fields{j}),'Chassis_pitch',H,[.18 .25 .34]);
 end
end
% Each leg is an explicit one-DOF four-bar loop. Geometry starts at CAD 45 deg.
for leg=1:2
 prefix=['Leg' num2str(leg) '_'];suffix=['_' num2str(leg)];zside=.10987;if leg==2,zside=-.11013;end
 A=[cad.points.A(1:2);zside];B=[cad.points.B(1:2);zside];C=[cad.points.C(1:2);zside];D=[cad.points.D(1:2);zside];E=[cad.points.E(1:2);zside];
 ao=[prefix 'Hip_origin'];transform(ao,(A-H).',eye(3),[1200 200+300*leg 1250 245+300*leg]);link('Chassis_pitch','RConn',1,ao,'LConn',1);
 hip=[prefix 'Hip'];driven(hip,'Revolute Joint',6,'rad',[1290 200+300*leg 1350 245+300*leg]);link(ao,'RConn',1,hip,'LConn',1);
 de=[prefix 'Thigh_end'];transform(de,(D-A).',eye(3),[1400 200+300*leg 1450 245+300*leg]);link(hip,'RConn',1,de,'LConn',1);
 knee=[prefix 'Knee'];passive(knee);link(de,'RConn',1,knee,'LConn',1);
 bo=[prefix 'Tie_origin'];transform(bo,(B-H).',eye(3),[1200 300+300*leg 1250 345+300*leg]);link('Chassis_pitch','RConn',1,bo,'LConn',1);
 tie=[prefix 'Tie'];passive(tie);link(bo,'RConn',1,tie,'LConn',1);
 ce=[prefix 'Tie_end'];transform(ce,(C-B).',eye(3),[1400 300+300*leg 1450 345+300*leg]);link(tie,'RConn',1,ce,'LConn',1);
 close=[prefix 'Closing_pin'];passive(close);set_param([mdl '/' close],'PositionTargetSpecify','off');link(ce,'RConn',1,close,'LConn',1);
 dc=[prefix 'Lower_rear'];transform(dc,(C-D).',eye(3),[1530 300+300*leg 1580 345+300*leg]);link(knee,'RConn',1,dc,'LConn',1);link(dc,'RConn',1,close,'RConn',1);
 attach([prefix 'Thigh_CAD'],cad.items.(['AD' suffix]),hip,A,[.12 .5 .72]);
 attach([prefix 'Tie_CAD'],cad.items.(['CB' suffix]),tie,B,[.9 .6 .15]);
 attach([prefix 'Lower_CAD'],cad.items.(['CD_DE' suffix]),knee,D,[.1 .55 .44]);
 motor=fields{find(startsWith(fields,'Motor') & endsWith(fields,suffix),1)};attach([prefix 'Motor_CAD'],cad.items.(motor),knee,D,[.45 .48 .5]);
 we=[prefix 'Wheel_origin'];transform(we,(E-D).',eye(3),[1600 200+300*leg 1650 245+300*leg]);link(knee,'RConn',1,we,'LConn',1);
 wheel=[prefix 'Wheel'];channel=7;if leg==1,channel=8;end % CAD side 1 is robot right.
 driven(wheel,'Revolute Joint',channel,'rad',[1690 200+300*leg 1750 245+300*leg]);link(we,'RConn',1,wheel,'LConn',1);
 name=fields{find(contains(fields,'Wheel') & endsWith(fields,suffix),1)};attach([prefix 'Wheel_CAD'],cad.items.(name),wheel,E,[.1 .18 .26]);
end
% Ground is visual only: no hidden contact model is implied.
transform('Ground_frame',[.35 0 -.013],eye(3),[160 1100 220 1140]);link('World','one',1,'Ground_frame','LConn',1);
brick('Ground',[2.2 1.6 .025],[.78 .81 .84]);link('Ground_frame','RConn',1,'Ground','one',1);
for j=1:11
 nm=['GridX' num2str(j)];transform([nm '_frame'],[-.75+.2*(j-1) 0 .0001],eye(3),[300 1100+20*j 350 1130+20*j]);link('World','one',1,[nm '_frame'],'LConn',1);brick(nm,[.002 1.6 .001],[.95 .96 .97]);link([nm '_frame'],'RConn',1,nm,'one',1);
end
for j=1:9
 nm=['GridY' num2str(j)];transform([nm '_frame'],[.35 -.8+.2*(j-1) .0001],eye(3),[500 1100+20*j 550 1130+20*j]);link('World','one',1,[nm '_frame'],'LConn',1);brick(nm,[2.2 .002 .001],[.95 .96 .97]);link([nm '_frame'],'RConn',1,nm,'one',1);
end
a=Simulink.Annotation(mdl,['PHASE 1 INTEGRATED DEMONSTRATION' newline 'Online nonlinear reduced-order dynamics + scheduled LQR -> Simscape CAD pose.' newline 'Forward, left turn, reverse, right turn, raise, lower, return to neutral.' newline 'CAD scene is motion actuated. No wheel-ground contact, slip, roll or flight validation.' newline 'Independent physical balance model: balance_simscape.slx. Closed-loop geometry: linkage_simscape.slx.']);a.Position=[30 580];
for channel=9:22
 nm=['Evidence_logged_' num2str(channel)];add('simulink/Sinks/Terminator',nm,[450 100+20*channel 470 120+20*channel]);
 add_line(mdl,['Pose_and_evidence/' num2str(channel)],[nm '/1']);
end
save_system(mdl,fullfile(root,'matlab',[mdl '.slx']));
fprintf('Built %s\n',mdl);
 function add(lib,name,pos),add_block(lib,[mdl '/' name],'Position',pos);end
 function transform(name,t,R,pos)
  add('sm_lib/Frames and Transforms/Rigid Transform',name,pos);set_param([mdl '/' name],'TranslationMethod','Cartesian','TranslationCartesianOffset',mat2str(t,17),'RotationMethod','RotationMatrix','RotationMatrix',mat2str(R,17));
 end
 function driven(name,type,ch,unit,pos)
  add(['sm_lib/Joints/' type],name,pos);set_param([mdl '/' name],'MotionActuationMode','InputMotion','TorqueActuationMode','ComputedTorque');
  conv=[name '_motion'];add('nesl_utility/Simulink-PS Converter',conv,[pos(1) pos(2)-80 pos(1)+60 pos(2)-45]);
  set_param([mdl '/' conv],'Unit',unit,'FilteringAndDerivatives','filter','SimscapeFilterOrder','2','InputFilterTimeConstant','.02');
  add_line(mdl,['Pose_and_evidence/' num2str(ch)],[conv '/1'],'autorouting','on');link(conv,'one',1,name,'LConn',2);
 end
 function passive(name)
  add('sm_lib/Joints/Revolute Joint',name,[1500 500 1560 545]);set_param([mdl '/' name],'PositionTargetSpecify','on','PositionTargetValue','0','PositionTargetPriority','Low');
 end
 function attach(name,item,parent,origin,color)
  tr=[name '_frame'];transform(tr,(item.t(:)-origin).',item.R,[1800 300 1850 345]);link(parent,'RConn',1,tr,'LConn',1);
  add('sm_lib/Body Elements/File Solid',name,[1900 300 1970 355]);I=item.inertia_local;
  set_param([mdl '/' name],'ExtGeomFileName',item.file,'InertiaType','Custom','Mass',num2str(item.mass,17),'CenterOfMass',mat2str(item.com_local(:).',17),'MomentsOfInertia',mat2str(diag(I).',17),'ProductsOfInertia',mat2str([I(2,3),I(1,3),I(1,2)],17),'GraphicDiffuseColor',mat2str(color));link(tr,'RConn',1,name,'one',1);
 end
 function brick(name,dims,color)
  add('sm_lib/Body Elements/Brick Solid',name,[700 1100 780 1150]);set_param([mdl '/' name],'BrickDimensions',mat2str(dims),'BasedOnType','Mass','Mass','1','GraphicDiffuseColor',mat2str(color));
 end
 function ph=port(name,side,i)
  ports=get_param([mdl '/' name],'PortHandles');if strcmp(side,'one'),arr=[ports.LConn ports.RConn];else,arr=ports.(side);end;ph=arr(i);
 end
 function link(a,sa,ia,b,sb,ib),add_line(mdl,port(a,sa,ia),port(b,sb,ib),'autorouting','on');end
end
