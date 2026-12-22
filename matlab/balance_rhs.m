function dz=balance_rhs(z,tau,p,force)
% Nonlinear pure-rolling wheeled inverted pendulum; legs locked at 45 deg.
% z=[axle displacement; speed; COM tilt from upright; tilt rate].
% tau is SUM of wheel output torques. Motor reaction on body is -tau.
if nargin<4, force=0; end
v=z(2); th=z(3); w=z(4); ml=p.bodyMass*p.l;
H=[p.Me,ml*cos(th);ml*cos(th),p.J+p.bodyMass*p.l^2];
rhs=[tau/p.radius-p.b*v+ml*sin(th)*w^2+force;...
    -tau-p.bPitch*w+ml*p.g*sin(th)];
a=H\rhs; dz=[v;a(1);w;a(2)];
end
