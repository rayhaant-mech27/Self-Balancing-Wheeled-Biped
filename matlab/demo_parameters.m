function [p,cad]=demo_parameters()
% Demo-only repair of the unconstrained mirrored thigh placement.
% Original CAD export and original audit parameters remain unchanged.
p=robot_parameters();root=fileparts(fileparts(mfilename('fullpath')));
cad=jsondecode(fileread(fullfile(root,'cad','cad_parameters.json')));
item=cad.items.AD_1;
% Same thigh part, turned about its length axis so its face points inward.
item.R=item.R*diag([1 -1 -1]);item.t(3)=-.11013;
item.com=item.R*item.com_local(:)+item.t(:);
item.inertia=item.R*item.inertia_local*item.R.';
cad.items.AD_2=item;p.cadItemsOverride=struct('AD_2',item);
end
