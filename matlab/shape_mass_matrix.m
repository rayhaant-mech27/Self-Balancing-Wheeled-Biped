function [M,G,sh]=shape_mass_matrix(phi,q,p)
% Generalized coordinates [axle distance, clockwise chassis pitch, hip angle].
sh=shape_model(q,p);R=[cos(phi) sin(phi);-sin(phi) cos(phi)];
S=[0 1;-1 0];M=zeros(3);G=zeros(3,1);
for i=1:numel(sh.masses)
 J=[1 0 0;0 0 0];J(:,2)=R*S*sh.r(:,i);J(:,3)=R*sh.dr(:,i);
 a=[0 -1 sh.dalpha(i)];
 M=M+sh.masses(i)*(J.'*J)+sh.inertias(i)*(a.'*a);
 G=G+sh.masses(i)*p.g*J(2,:).';
end
M(1,1)=M(1,1)+2*p.wheelMass+2*p.wheelInertia/p.radius^2;
end
