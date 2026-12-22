function p = leg_parameters()
% Screenshot/HTML dimensions, not yet measured from the SolidWorks assembly.
% All lengths in metres. x points right and z points up in the side view.
p.AD = 0.135;
p.DE = 0.135;
p.CD = 0.025;
p.BC = 0.1488;
p.B = [-0.0268; 0.0434];
p.wheelRadius = 0.040;
p.chassisTop = 0.0691; % Above A; inherited from HTML, needs CAD confirmation.
p.branch = 1; % +1 selects the pictured assembly, -1 the other circle solution.
p.neutralDeg = 45;
p.operatingDeg = [25 62]; % Candidate interval, not verified collision limits.
end
