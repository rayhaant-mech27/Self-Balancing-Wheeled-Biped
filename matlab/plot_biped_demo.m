function plot_biped_demo(result)
root=setup_project();if nargin<1,s=load(fullfile(root,'results','biped_demo.mat'));result=s.result;end
t=result.Time;y=result.Data;
f=figure('Name','Biped demo: computed results','Color','w','Position',[50 70 1100 720]);tiledlayout(2,2);
nexttile;plot(t,y(:,10),'LineWidth',1.4);hold on;plot(t,y(:,20),'--');grid on;ylabel('Speed (m/s)');xlabel('Time (s)');legend('Actual','Command');title('Forward / reverse');
nexttile;plot(t,rad2deg(y(:,19)),'LineWidth',1.4);hold on;plot(t,rad2deg(y(:,21)),'--');grid on;ylabel('Yaw rate (deg/s)');xlabel('Time (s)');title('Left / right steering');
nexttile;yyaxis left;plot(t,rad2deg(y(:,12)),'LineWidth',1.4);ylabel('Hip angle (deg)');yyaxis right;plot(t,y(:,15),'LineWidth',1.4);ylabel('Required hip torque (N m)');grid on;xlabel('Time (s)');title('Raise / lower / return to neutral');
nexttile;plot(t,rad2deg(y(:,11)),'LineWidth',1.4);grid on;ylabel('COM tilt (deg)');xlabel('Time (s)');title('Balance response');
exportgraphics(f,fullfile(root,'results','biped_demo_results.png'),'Resolution',140);
end
