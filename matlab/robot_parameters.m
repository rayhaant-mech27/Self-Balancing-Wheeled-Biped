function p=robot_parameters()
% SI parameters from the exported CAD, with explicit Phase 1 assumptions.
root=fileparts(fileparts(mfilename('fullpath')));
c=jsondecode(fileread(fullfile(root,'cad','cad_parameters.json')));
p.totalMass=c.total.mass; p.bodyMass=c.body.mass;
p.wheelMass=c.wheel_mass; p.wheelInertia=c.wheel_axial_inertia;
p.radius=.04; p.track=c.track; p.g=9.80665;
p.l=norm(c.body_axle_offset); p.beta=atan2(c.body_axle_offset(1),c.body_axle_offset(2));
p.J=c.body.inertia(3,3); % CAD Z is lateral; therefore pitch is about CAD Z.
p.Me=p.totalMass+2*p.wheelInertia/p.radius^2;
p.Jyaw=c.total.inertia(2,2)+2*p.wheelInertia*(p.track/(2*p.radius))^2;
p.b=0.05; p.bPitch=0.002; p.bYaw=0.005; % Assumed small viscous losses.
p.torqueLimit=.45; % N*m PER WHEEL. Scenario ceiling from supplied label, not a verified torque curve.
p.Ts=.005; % 200 Hz ideal full-state feedback, zero sensor delay/noise.
p.Q=diag([20 3 220 6]); p.R=1;
p.initialTilt=deg2rad(5);
p.leg=leg_parameters();
p.leg.AD=c.lengths.AD;p.leg.BC=c.lengths.BC;p.leg.CD=c.lengths.CD;p.leg.DE=c.lengths.DE;
p.leg.B=[c.lengths.Bx;c.lengths.Bz];
p.leg.chassisTop=c.chassis_top_above_hip;
end
