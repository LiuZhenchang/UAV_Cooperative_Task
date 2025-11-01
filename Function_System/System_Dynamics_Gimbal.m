function dx = System_Dynamics_Gimbal(u)
dx=zeros(1,3);
dx(1) = u(1);
dx(2) = u(2);
dx(3) = u(3);
end

