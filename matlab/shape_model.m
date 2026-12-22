function sh=shape_model(q,p)
% Planar positions of each non-wheel CAD COM relative to the wheel axle.
% Both legs have the same hip angle. CAD X/Y define the sagittal plane.
persistent cad fields masses inertias
if isempty(cad)
 root=fileparts(fileparts(mfilename('fullpath')));cad=jsondecode(fileread(fullfile(root,'cad','cad_parameters.json')));
 fields=fieldnames(cad.items);fields=fields(~contains(fields,'Wheel'));
 masses=zeros(1,numel(fields));inertias=masses;
 for j=1:numel(fields),item=cad.items.(fields{j});masses(j)=item.mass;inertias(j)=item.inertia(3,3);end
end
activeInertias=inertias;
if isfield(p,'cadItemsOverride')
 for i=1:numel(fields)
  if isfield(p.cadItemsOverride,fields{i}),item=p.cadItemsOverride.(fields{i});activeInertias(i)=item.inertia(3,3);end
 end
end
[r,alpha]=positions(q);dq=1e-5;[rp,ap]=positions(q+dq);[rm,am]=positions(q-dq);
dr=(rp-rm)/(2*dq);da=(ap-am)/(2*dq);
com=sum(r.*masses,2)/sum(masses);dc=sum(dr.*masses,2)/sum(masses);
J=sum(activeInertias+masses.*sum((r-com).^2,1));
sh=struct('r',r,'dr',dr,'dalpha',da,'masses',masses,'inertias',activeInertias,'com',com,...
 'beta',atan2(com(1),com(2)),'betaPrime',(com(2)*dc(1)-com(1)*dc(2))/dot(com,com),'l',norm(com),'J',J);
    function [r,alpha]=positions(hip)
        s=leg_fk(hip,p.leg);s0=leg_fk(pi/4,p.leg);assert(s.valid,'Hip geometry invalid');
        a=[-pi/2-hip,atan2(s.C(2)-s.B(2),s.C(1)-s.B(1)),atan2(s.E(2)-s.D(2),s.E(1)-s.D(1))];
        a0=[-3*pi/4,atan2(s0.C(2)-s0.B(2),s0.C(1)-s0.B(1)),atan2(s0.E(2)-s0.D(2),s0.E(1)-s0.D(1))];
        r=zeros(2,numel(fields));alpha=zeros(1,numel(fields));
        A=cad.points.A(1:2);D0=cad.points.D(1:2);B0=cad.points.B(1:2);
        for i=1:numel(fields)
            item=cad.items.(fields{i});
            if isfield(p,'cadItemsOverride') && isfield(p.cadItemsOverride,fields{i}),item=p.cadItemsOverride.(fields{i});end
            c0=item.com(1:2);
            if startsWith(fields{i},'AD_'),idx=1;origin=A;current=[0;0];
            elseif startsWith(fields{i},'CB_'),idx=2;origin=B0;current=s.B;
            elseif startsWith(fields{i},'CD_DE_') || startsWith(fields{i},'Motor'),idx=3;origin=D0;current=s.D;
            else,idx=0;origin=A;current=[0;0];end
            % Mirrored parts share the same sagittal geometry and COM positions.
            if idx>0,delta=a(idx)-a0(idx);R=[cos(delta) -sin(delta);sin(delta) cos(delta)];alpha(i)=a(idx);else,R=eye(2);end
            r(:,i)=current+R*(c0-origin)-s.E;
        end
    end
end
