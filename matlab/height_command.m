function [q,dq,ddq]=height_command(t)
% Smooth quintic transitions, with zero endpoint velocity and acceleration.
knots=[0 2 8 10 18 20 26 28];angles=deg2rad([45 45 25 25 62 62 45 45]);
k=find(t>=knots,1,'last');if isempty(k),k=1;end
if k>=numel(knots),q=angles(end);dq=0;ddq=0;return;end
T=knots(k+1)-knots(k);s=(t-knots(k))/T;delta=angles(k+1)-angles(k);
q=angles(k)+delta*(10*s^3-15*s^4+6*s^5);
dq=delta*(30*s^2-60*s^3+30*s^4)/T;
ddq=delta*(60*s-180*s^2+120*s^3)/T^2;
end
