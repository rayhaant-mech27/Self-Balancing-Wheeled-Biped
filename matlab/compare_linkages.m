function comparison=compare_linkages()
root=fileparts(fileparts(mfilename('fullpath')));p=robot_parameters();params={leg_parameters(),p.leg};
names={'Webpage reference','Exported CAD'};data=[];q=(25:.01:62).';
for j=1:2
    vals=zeros(numel(q),4);
    for k=1:numel(q)
        s=leg_fk(deg2rad(q(k)),params{j});assert(s.valid);
        vals(k,:)=[s.E(1)*1000,s.height*1000,s.muDeg,s.closureResidual];
    end
    n=leg_fk(pi/4,params{j});
    data(j,:)=[params{j}.BC*1000,params{j}.B.'*1000,n.height*1000,n.E(1)*1000,...
        max(abs(vals(:,1))),min(vals(:,2)),max(vals(:,2)),max(vals(:,2))-min(vals(:,2)),min(vals(:,3))];
    traces{j}=vals; %#ok<AGROW>
end
comparison=array2table(data,'RowNames',names,'VariableNames',{'BC_mm','Bx_mm','Bz_mm',...
 'neutral_height_mm','neutral_wheel_offset_mm','max_wheel_offset_mm','min_height_mm','max_height_mm','stroke_mm','min_transmission_deg'});
writetable(comparison,fullfile(root,'results','geometry_comparison.csv'),'WriteRowNames',true);disp(comparison);
cad=jsondecode(fileread(fullfile(root,'cad','cad_parameters.json')));
n=leg_fk(pi/4,p.leg);cadE=cad.points.E(1:2)-cad.points.A(1:2);
assert(norm(n.E-cadE)<1e-10,'CAD pin positions do not match exact FK');
f=figure('Visible','off','Color','w','Position',[100 100 1050 430]);tiledlayout(1,2);
nexttile;plot(q,traces{1}(:,1),q,traces{2}(:,1),'LineWidth',1.7);grid on;xlabel('Hip angle (deg)');ylabel('Wheel offset from hip (mm)');legend(names,'Location','best');title('The CAD and webpage have different wheel paths');
nexttile;plot(q,traces{1}(:,2),q,traces{2}(:,2),'LineWidth',1.7);grid on;xlabel('Hip angle (deg)');ylabel('Overall height (mm)');legend(names,'Location','best');title('Height includes each baseline chassis');
exportgraphics(f,fullfile(root,'results','geometry_comparison.png'),'Resolution',160);close(f);
end
