function [v,yawRate,q,dq,ddq,stage]=mission_command(t)
% Repeatable review demonstration. Positive yaw turns left.
v=0;yawRate=0;q=pi/4;dq=0;ddq=0;stage=1;
if t>=2 && t<6,v=.12;stage=2;
elseif t>=6 && t<10,v=.10;yawRate=.35;stage=3;
elseif t>=10 && t<12,stage=4;
elseif t>=12 && t<16,v=-.10;stage=5;
elseif t>=16 && t<20,v=-.08;yawRate=-.35;stage=6;
elseif t>=20 && t<23,stage=7;
elseif t>=23
 knots=[23 29 31 37 39 45 48];angles=deg2rad([45 25 25 62 62 45 45]);
 idx=find(t>=knots,1,'last');idx=min(idx,numel(knots)-1);
 T=knots(idx+1)-knots(idx);s=max(0,min(1,(t-knots(idx))/T));delta=angles(idx+1)-angles(idx);
 q=angles(idx)+delta*(10*s^3-15*s^4+6*s^5);
 dq=delta*(30*s^2-60*s^3+30*s^4)/T;
 ddq=delta*(60*s-180*s^2+120*s^3)/T^2;
 stage=7+idx;
end
end
