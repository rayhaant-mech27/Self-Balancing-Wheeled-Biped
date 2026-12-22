function biped_linkage_app()
% BIPED_LINKAGE_APP Interactive ideal four-bar geometry, base MATLAB R2024b.
% Run by typing biped_linkage_app in the Command Window.
rp=robot_parameters(); baseline=rp.leg;p=baseline; angle=45; phase=asin((45-43.5)/18.5);
f=figure('Name','Biped linkage | geometry study, not dynamics','NumberTitle','off',...
    'Color','w','Position',[100 80 1180 780],'CloseRequestFcn',@closeApp);
animation=timer('ExecutionMode','fixedSpacing','Period',0.06,'TimerFcn',@stepAnimation);
ax=axes(f,'Position',[.07 .34 .52 .56]);
ax2=axes(f,'Position',[.68 .61 .28 .30]);
info=uicontrol(f,'Style','text','Units','normalized','Position',[.64 .30 .34 .22],...
    'BackgroundColor','w','HorizontalAlignment','left','FontSize',11);
uicontrol(f,'Style','text','Units','normalized','Position',[.07 .225 .17 .025],...
    'String','Hip angle: 20 to 68 deg','BackgroundColor','w');
slider=uicontrol(f,'Style','slider','Units','normalized','Position',[.25 .23 .35 .025],...
    'Min',20,'Max',68,'Value',angle,'Callback',@changeAngle);
labels={'AD (mm)','DE (mm)','CD (mm)','BC (mm)','Bx (mm)','Bz (mm)'};
source=uicontrol(f,'Style','popupmenu','Units','normalized','Position',[.65 .97 .30 .025],...
    'String',{'Exported CAD baseline','Original webpage reference'},'Callback',@changeSource);
vals=[p.AD p.DE p.CD p.BC p.B.']*1000;
edits=gobjects(1,6);
for j=1:6
    xpos=.07+(j-1)*.145;
    uicontrol(f,'Style','text','Units','normalized','Position',[xpos .16 .12 .025],...
        'String',labels{j},'BackgroundColor','w');
    edits(j)=uicontrol(f,'Style','edit','Units','normalized','Position',[xpos .12 .12 .035],...
        'String',num2str(vals(j)),'Callback',@changeParams);
end
play=uicontrol(f,'Style','togglebutton','Units','normalized','Position',[.65 .23 .13 .04],...
    'String','Play loop','Callback',@toggleAnimation);
uicontrol(f,'Style','pushbutton','Units','normalized','Position',[.80 .23 .15 .04],...
    'String','Restore baseline','Callback',@reset);
uicontrol(f,'Style','text','Units','normalized','Position',[.07 .035 .88 .06],...
    'String','Angle is from downward vertical toward the rearward knee. Red locus: wheel path relative to chassis. Candidate range 25-62 deg; collisions not checked.',...
    'BackgroundColor','w','HorizontalAlignment','left');
redraw();
    function toggleAnimation(~,~)
        if play.Value
            phase=asin(max(-1,min(1,(angle-43.5)/18.5)));
            play.String='Pause'; start(animation);
        else
            stop(animation); play.String='Play loop';
        end
    end
    function stepAnimation(~,~)
        if ~isgraphics(f), return; end
        phase=phase+2*pi*0.06/6; angle=43.5+18.5*sin(phase);
        slider.Value=angle; redraw(); drawnow limitrate;
    end
    function closeApp(~,~)
        stop(animation); delete(animation); delete(f);
    end
    function changeAngle(~,~)
        angle=slider.Value; redraw();
    end
    function changeParams(~,~)
        v=arrayfun(@(h) str2double(h.String),edits)/1000;
        if any(~isfinite(v)) || any(v(1:4)<=0)
            info.String='Enter finite values and positive link lengths.'; return
        end
        p.AD=v(1);p.DE=v(2);p.CD=v(3);p.BC=v(4);p.B=v(5:6).';redraw();
    end
    function reset(~,~)
        stop(animation); play.Value=0; play.String='Play loop';
        p=baseline; angle=45; slider.Value=angle;
        vals=[p.AD p.DE p.CD p.BC p.B.']*1000;
        for i=1:6, edits(i).String=num2str(vals(i)); end
        redraw();
    end
    function changeSource(~,~)
        if source.Value==1,baseline=rp.leg;else,baseline=leg_parameters();end
        reset([],[]);
    end
    function redraw()
        s=leg_fk(deg2rad(angle),p); qa=linspace(20,68,300); locus=nan(2,numel(qa));
        for i=1:numel(qa)
            si=leg_fk(deg2rad(qa(i)),p); if si.valid, locus(:,i)=si.E*1000; end
        end
        cla(ax); hold(ax,'on'); plot(ax,locus(1,:),locus(2,:),'r:','LineWidth',1.5);
        if s.valid
            drawbar(s.A,s.B,[.4 .4 .4]); drawbar(s.A,s.D,[0 .45 .8]);
            drawbar(s.B,s.C,[.85 .60 0]); drawbar(s.C,s.E,[0 .6 .4]);
            pts=[s.A s.B s.C s.D s.E]*1000; names='ABCDE';
            plot(ax,pts(1,:),pts(2,:),'ko','MarkerFaceColor','w');
            for i=1:5, text(ax,pts(1,i)+4,pts(2,i)+4,names(i),'FontWeight','bold'); end
            phi=linspace(0,2*pi,100);
            plot(ax,1000*(s.E(1)+p.wheelRadius*cos(phi)),...
                1000*(s.E(2)+p.wheelRadius*sin(phi)),'k','LineWidth',2);
            yline(ax,1000*(s.E(2)-p.wheelRadius),'k:');
            info.String=sprintf(['Hip angle: %.2f deg\nOverall height: %.2f mm\n' ...
                'Wheel offset from A: %+.3f mm\nTransmission angle: %.2f deg\n' ...
                'Knee angle ADE: %.2f deg\nLoop residual: %.2g m'],...
                angle,s.height*1000,s.E(1)*1000,s.muDeg,s.kneeDeg,s.closureResidual);
        else
            info.String=sprintf('No nonsingular loop closure at %.2f deg.',angle);
        end
        axis(ax,'equal');
        if s.valid
            ylim(ax,[min([locus(2,:) s.E(2)*1000],[],'omitnan')-p.wheelRadius*1000-15,...
                max([0 p.B(2)*1000])+30]);
        end
        grid(ax,'on'); xlabel(ax,'x relative to hip (mm)'); ylabel(ax,'z relative to hip (mm)');
        title(ax,'Chassis frame: A at origin; upper-left assembly branch');
        plot(ax2,qa,locus(1,:),'LineWidth',1.5); grid(ax2,'on'); xline(ax2,angle,':');
        xlabel(ax2,'Hip angle (deg)'); ylabel(ax2,'Wheel x (mm)'); title(ax2,'Horizontal wheel-path deviation');
    end
    function drawbar(a,b,color)
        plot(ax,1000*[a(1) b(1)],1000*[a(2) b(2)],'-','Color',color,'LineWidth',4);
    end
end
