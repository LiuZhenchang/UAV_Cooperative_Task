function z1_hat = ESO_traget_pos(dv,y,t)
h=1;  %仿真步长

a0=[1;1;1]; %频率，越大频率越大
a1=[1;1;1];
b0=[1;1;1];
b1=[1;1;1];

q0=[1;1;1];
q1=[1;1;1];
p0=[2;2;2];  %越大，振幅和频率越大
p1=[2;2;2];

beta01=1;

persistent z1 z2 z3
if isempty(z1)  
    z1=y;
    z2=dv;
    z3=[0;0;0];
end
 
z1k=z1;
z2k=z2;
z3k=z3;
 
e1=z1-y;  %推测目前的超调，是由于e1仅能反应速度差，而不是加速度差，导致加速度的控制有延后性  %引入e2
e2=z2-dv;


v1=z3k-((a0.^2.*(abs(e2)).^(2-2*q0./p0)).*sign(e2)+(b0.^2.*(abs(e2)).^(q0./p0)).*sign(e2)+2*a0.*b0.*abs(e2).*sign(e2));

z1=z1k+h*z2k-h*beta01*e1;
z2=z2k+h*([-0.8*sin(t/5);-0.8*cos(t/5);0]+v1);  %dpqr=pqrdot-f_pqr-g_pqr*in(11:13); %干扰 
z3=z3k-h*((a1.^2.*(abs(z3k-v1)).^(2-2*q1./p1)).*sign(z3k-v1)+(b1.^2.*(abs(z3k-v1)).^(q1./p1)).*sign(z3k-v1)+2*a1.*b1.*abs(z3k-v1).*sign(z3k-v1));
 
 
z1_hat=z1;
z2_hat=z2;
z3_hat=z3;

end