function c=design_balance_lqr(p)
% Linearize independently by centred differences and discretize exactly.
epsi=1e-6; A=zeros(4); x=zeros(4,1);
for j=1:4, d=x;d(j)=epsi; A(:,j)=(balance_rhs(d,0,p)-balance_rhs(-d,0,p))/(2*epsi);end
B=(balance_rhs(x,epsi,p)-balance_rhs(x,-epsi,p))/(2*epsi);
% Analytical linearization is checked against the nonlinear implementation.
H=[p.Me,p.bodyMass*p.l;p.bodyMass*p.l,p.J+p.bodyMass*p.l^2];
Aa=zeros(4);Aa(1,2)=1;Aa(3,4)=1;
Aa([2 4],[2 3 4])=H\[-p.b,0,0;0,p.bodyMass*p.g*p.l,-p.bPitch];
Ba=zeros(4,1);Ba([2 4])=H\[1/p.radius;-1];
assert(norm(A-Aa,inf)<1e-7 && norm(B-Ba,inf)<1e-7,'Linearization mismatch');
assert(rank(ctrb(A,B))==4,'Uncontrollable balance model');
E=expm([A B;zeros(1,5)]*p.Ts);Ad=E(1:4,1:4);Bd=E(1:4,5);
[K,~,poles]=dlqr(Ad,Bd,p.Q,p.R);
assert(all(abs(poles)<1),'Unstable discrete feedback poles');
c=struct('A',A,'B',B,'Ad',Ad,'Bd',Bd,'K',K,'poles',poles,'Q',p.Q,'R',p.R,'Ts',p.Ts);
end
