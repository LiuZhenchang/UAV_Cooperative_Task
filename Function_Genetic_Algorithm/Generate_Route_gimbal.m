function gimbal_series = Generate_Route_gimbal(uav,u0,N)
ts=1;
X=[uav.phi_g uav.theta_g uav.psi_g];
gimbal_series=zeros(N,3);
for i=1:N
    u=u0(3*(i-1)+1:3*i);
    dx=System_Dynamics_Gimbal(u);
    X=X+dx*ts;
    gimbal_state=[X(1) X(2) X(3)];
    gimbal_series(i,:)=gimbal_state;
end
end

