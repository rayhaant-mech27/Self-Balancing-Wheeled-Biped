function [sys,x0,str,ts]=mission_plant(t,x,~,flag)
% Online sampled nonlinear dynamics + LQR. Simscape receives pose outputs;
% the CAD scene does not provide wheel-contact feedback to this plant.
% States: s,v,phi,w,yaw,yawRate,X,Y,wheelL,wheelR,sRef,vRef,yawRef.
persistent p qs Ks
x0=[];str=[];ts=[];
switch flag
 case 0
  p=demo_parameters();p.Ts=.01;qs=deg2rad(25:62);Ks=zeros(numel(qs),4);
  for j=1:numel(qs),sh=shape_model(qs(j),p);pj=p;pj.l=sh.l;pj.J=sh.J;c=design_balance_lqr(pj);Ks(j,:)=c.K;end
  sizes=simsizes;sizes.NumContStates=0;sizes.NumDiscStates=13;sizes.NumOutputs=22;sizes.NumInputs=0;sizes.DirFeedthrough=0;sizes.NumSampleTimes=1;
  sys=simsizes(sizes);sh=shape_model(pi/4,p);x0=zeros(13,1);x0(3)=deg2rad(2)-sh.beta;ts=[p.Ts 0];
 case 2
  if t>0 && abs(t/5-round(t/5))<1e-8,fprintf('Mission simulation: %.0f / 48 s\n',t);end
  [v,yr,q,dq,ddq]=mission_command(t);h=p.Ts;
  vr=x(12)+max(-.12*h,min(.12*h,v-x(12)));rr=x(13)+max(-.3*h,min(.3*h,yr-x(13)));sr=x(11)+h*vr;
  tau=control(x,sr,vr,rr,q,dq,ddq);z=x(1:4);
  [q2,dq2,ddq2]=shape_command(t+h/2);[q3,dq3,ddq3]=shape_command(t+h);
  a=height_rhs(z,sum(tau),p,q,dq,ddq);b=height_rhs(z+h*a/2,sum(tau),p,q2,dq2,ddq2);
  c=height_rhs(z+h*b/2,sum(tau),p,q2,dq2,ddq2);d=height_rhs(z+h*c,sum(tau),p,q3,dq3,ddq3);
  xn=x;xn(1:4)=z+h*(a+2*b+2*c+d)/6;
  acc=(p.track/(2*p.radius)*(tau(2)-tau(1))-p.bYaw*x(6))/p.Jyaw;
  xn(6)=x(6)+h*acc;xn(5)=x(5)+h*(x(6)+xn(6))/2;
  speed=(x(2)+xn(2))/2;psi=(x(5)+xn(5))/2;rate=(x(6)+xn(6))/2;
  xn(7:8)=x(7:8)+h*speed*[cos(psi);sin(psi)];
  xn(9:10)=x(9:10)+h/p.radius*[speed-p.track*rate/2;speed+p.track*rate/2];
  xn(11:13)=[sr;vr;rr];
  assert(all(isfinite(xn)) && abs(xn(3))<deg2rad(25),'Mission exceeds tilt range');sys=xn;
 case 3
  [~,~,q,dq,ddq,stage]=mission_command(t);[tau,hip,tilt]=control(x,x(11),x(12),x(13),q,dq,ddq);
  fk=leg_fk(q,p.leg);phi=x(3);R=[cos(phi) sin(phi);-sin(phi) cos(phi)];offset=-R*fk.E;
  hipXYZ=[x(7)+offset(1)*cos(x(5));x(8)+offset(1)*sin(x(5));p.radius+offset(2)];
  f0=leg_fk(pi/4,p.leg);a0=atan2(f0.E(2)-f0.D(2),f0.E(1)-f0.D(1));aq=atan2(fk.E(2)-fk.D(2),fk.E(1)-fk.D(1));
  wheel=-x(9:10)+phi-(aq-a0);
  sys=[hipXYZ;x(5);-phi;pi/4-q;wheel;x(1:2);tilt;q;tau;hip;x(7:8);x(5:6);x(12:13);stage];
 case {1,4,9},sys=[];
 otherwise,error('Unsupported S-function flag');
end
 function [tau,hip,tilt]=control(state,sr,vr,rr,q,dq,ddq)
  sh=shape_model(q,p);K=interp1(qs,Ks,q);tilt=state(3)+sh.beta;
  sumtau=-K*[state(1)-sr;state(2)-vr;tilt;state(4)+sh.betaPrime*dq];
  difference=(2*p.radius/p.track)*(p.Jyaw*5*(rr-state(6))+p.bYaw*state(6));
  raw=[sumtau-difference;sumtau+difference]/2;tau=max(-p.torqueLimit,min(p.torqueLimit,raw));
  [~,hip]=height_rhs(state(1:4),sum(tau),p,q,dq,ddq);
 end
end
function [q,dq,ddq]=shape_command(t)
[~,~,q,dq,ddq]=mission_command(t);
end
