function [dz,hipTorque]=height_rhs(z,tau,p,q,dq,ddq)
phi=z(3);v=[z(2);z(4);dq];epsi=2e-5;
[M,G,sh]=shape_mass_matrix(phi,q,p);
dP=(shape_mass_matrix(phi+epsi,q,p)-shape_mass_matrix(phi-epsi,q,p))/(2*epsi);
dQ=(shape_mass_matrix(phi,q+epsi,p)-shape_mass_matrix(phi,q-epsi,p))/(2*epsi);
C=(dP*v(2)+dQ*v(3))*v-.5*[0;v.'*dP*v;v.'*dQ*v];
% Wheel stators follow the shank: alpha_shank(q)-phi in CCW coordinates.
idx=find(abs(sh.dalpha)>1e-6,1,'last'); %#ok<NASGU>
step=1e-5;sp=leg_fk(q+step,p.leg);sm=leg_fk(q-step,p.leg);
ap=atan2(sp.E(2)-sp.D(2),sp.E(1)-sp.D(1));am=atan2(sm.E(2)-sm.D(2),sm.E(1)-sm.D(1));
ashank=(ap-am)/(2*step);
Qwheel=[tau/p.radius;-tau;tau*ashank];damping=[p.b*v(1);p.bPitch*v(2);0];
acc=M(1:2,1:2)\(Qwheel(1:2)-C(1:2)-G(1:2)-damping(1:2)-M(1:2,3)*ddq);
dz=[z(2);acc(1);z(4);acc(2)];
hipTorque=.5*(M(3,:)*[acc;ddq]+C(3)+G(3)-Qwheel(3));
end
