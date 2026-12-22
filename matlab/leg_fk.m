function s = leg_fk(theta,p)
% LEG_FK Exact planar loop closure. theta in radians, measured from downward
% vertical towards negative x. C-D-E is ONE rigid collinear body.
% Four-bar loop: A-D-C-B-A. E is an extension, not a fifth loop joint.
arguments
    theta (1,1) double {mustBeFinite}
    p struct
end
assert(all([p.AD p.DE p.CD p.BC p.wheelRadius]>0),'Lengths must be positive.');
assert(ismember(p.branch,[-1 1]),'branch must be +1 or -1.');
A=[0;0]; B=p.B(:); D=p.AD*[-sin(theta);-cos(theta)];
v=B-D; d=norm(v);
s=struct('valid',false,'A',A,'B',B,'D',D,'C',[NaN;NaN],...
    'E',[NaN;NaN],'height',NaN,'muDeg',NaN,'kneeDeg',NaN,...
    'jacobian',[NaN;NaN],'closureResidual',NaN,'singular',true);
% Exclude tangent configurations: the two assembly branches merge there.
if d<=abs(p.BC-p.CD)+1e-12 || d>=p.BC+p.CD-1e-12
    return
end
u=v/d; a=(p.CD^2-p.BC^2+d^2)/(2*d);
h=sqrt(max(0,p.CD^2-a^2));
C=D+a*u+p.branch*h*[-u(2);u(1)];
E=D+(p.DE/p.CD)*(D-C);
clamp=@(x) max(-1,min(1,x));
alpha=acosd(clamp(dot(B-C,D-C)/(p.BC*p.CD)));
s.valid=true; s.C=C; s.E=E;
s.height=p.wheelRadius-E(2)+p.chassisTop;
s.muDeg=min(alpha,180-alpha);
s.kneeDeg=acosd(clamp(dot(A-D,E-D)/(p.AD*p.DE)));
s.closureResidual=max(abs([norm(D-A)-p.AD;norm(C-B)-p.BC;...
    norm(C-D)-p.CD;norm(E-D)-p.DE]));
% Differentiate |C-D|^2=CD^2 and |C-B|^2=BC^2.
% Solve for dC/dtheta, then differentiate E=D+DE/CD*(D-C).
Dprime=p.AD*[-cos(theta);sin(theta)];
G=[(C-D).';(C-B).'];
s.singular=rcond(G)<1e-8;
if ~s.singular
    Cprime=G\[dot(C-D,Dprime);0];
    s.jacobian=(1+p.DE/p.CD)*Dprime-(p.DE/p.CD)*Cprime;
end
end
