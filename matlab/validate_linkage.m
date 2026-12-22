function results = validate_linkage(outdir)
% VALIDATE_LINKAGE Reproducible checks, plots and CSV. Base MATLAB only.
% This validates ideal geometry, NOT actuator capability or dynamic balance.
if nargin<1, outdir=fullfile(fileparts(mfilename('fullpath')),'results'); end
if ~isfolder(outdir), mkdir(outdir); end
p=leg_parameters(); angles=linspace(p.operatingDeg(1),p.operatingDeg(2),3701).';
n=numel(angles); data=zeros(n,8); jacError=zeros(n,1);
for k=1:n
    q=deg2rad(angles(k)); s=leg_fk(q,p);
    assert(s.valid && ~s.singular,'Invalid/singular configuration at %g deg.',angles(k));
    delta=1e-6; sp=leg_fk(q+delta,p); sm=leg_fk(q-delta,p);
    jacFD=(sp.E-sm.E)/(2*delta);
    jacError(k)=norm(s.jacobian-jacFD,inf);
    % Independent physical checks: closure, collinearity and opposed C/E rays.
    assert(s.closureResidual<1e-10,'Loop closure residual exceeded tolerance.');
    cross2=(s.C(1)-s.D(1))*(s.E(2)-s.D(2))-(s.C(2)-s.D(2))*(s.E(1)-s.D(1));
    assert(abs(cross2)<1e-12 && dot(s.C-s.D,s.E-s.D)<0,'C-D-E ordering failed.');
    data(k,:)=[angles(k),s.E.'*1000,s.height*1000,s.muDeg,s.kneeDeg,s.jacobian.'*1000];
end
assert(max(jacError)<1e-6,'Analytic Jacobian disagrees with finite differences.');
neutral=leg_fk(deg2rad(p.neutralDeg),p);
assert(norm(neutral.D-[-1;-1]*p.AD/sqrt(2))<1e-12,'45 degree convention failed.');
other=p; other.branch=-1; otherSol=leg_fk(deg2rad(45),other);
assert(otherSol.valid && norm(otherSol.C-neutral.C)>1e-3,'Assembly branch selection failed.');
bad=p; bad.B=[1;1]; invalid=leg_fk(deg2rad(45),bad);
assert(~invalid.valid,'Impossible geometry must be rejected.');
results=array2table(data,'VariableNames',{'hip_deg','wheel_x_mm','wheel_z_mm',...
    'overall_height_mm','transmission_deg','knee_deg','dx_dtheta_mm_rad','dz_dtheta_mm_rad'});
writetable(results,fullfile(outdir,'linkage_sweep.csv'));
f=figure('Visible','off','Color','w','Position',[100 100 1150 760]);
tiledlayout(f,2,2,'Padding','compact');
nexttile; plot(data(:,1),data(:,2),'LineWidth',1.7); grid on;
xlabel('Hip angle (deg)'); ylabel('Wheel x relative to hip (mm)'); yline(0,':');
title('Departure from vertical line through A');
nexttile; plot(data(:,1),data(:,4),'LineWidth',1.7); grid on;
xlabel('Hip angle (deg)'); ylabel('Overall height (mm)'); title('Upright chassis, level ground');
nexttile; plot(data(:,1),data(:,5),'LineWidth',1.7); grid on;
xlabel('Hip angle (deg)'); ylabel('Transmission angle (deg)'); title('Acute angle between BC and CD');
nexttile; plot(data(:,2),data(:,3),'LineWidth',1.7); grid on; axis equal;
xlabel('Wheel x (mm)'); ylabel('Wheel z (mm)'); title('Wheel locus in chassis frame');
exportgraphics(f,fullfile(outdir,'linkage_validation.png'),'Resolution',160); close(f);
fid=fopen(fullfile(outdir,'validation_summary.txt'),'w'); assert(fid>=0);
cleanup=onCleanup(@() fclose(fid));
report=sprintf(['PASS: %d configurations, %.2f to %.2f deg.\n' ...
    'Neutral wheel (x,z): (%.6f, %.6f) mm\n' ...
    'Neutral overall height: %.6f mm\n' ...
    'Max |wheel x| relative to A: %.6f mm\n' ...
    'Height range: %.6f to %.6f mm\nHeight stroke: %.6f mm\n' ...
    'Minimum transmission angle: %.6f deg\n' ...
    'Maximum analytic/finite-difference Jacobian error: %.3g m/rad\n' ...
    'Loop-length residual tolerance: 1e-10 m. Branch and infeasible-geometry checks passed.\n' ...
    'Dimensions from supplied HTML/screenshots; CAD geometry not yet verified.\n' ...
    'No collision, strength, torque, stability or hopping claim is made by this test.\n'],...
    n,angles(1),angles(end),neutral.E*1000,neutral.height*1000,...
    max(abs(data(:,2))),min(data(:,4)),max(data(:,4)),max(data(:,4))-min(data(:,4)),...
    min(data(:,5)),max(jacError));
fprintf(fid,'%s',report); fprintf('%s',report);
end
