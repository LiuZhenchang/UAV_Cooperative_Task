%**********************************************************************************************************************************
% Discription:systemdynamic(3d-dot dynamic&der cal)
% Author: laotoudadianhua22
%**********************************************************************************************************************************function dx = systemDynamics(x, u)
   function dx=systemDynamics(x,u)
    v = x(4); theta = x(5); psi = x(6);
    a = u(1); q = u(2); r = u(3);
    
    dx = zeros(6,1);
    dx(1) = v * cos(theta) * cos(psi); % x_dot
    dx(2) = v * cos(theta) * sin(psi); % y_dot
    dx(3) = v * sin(theta);            % z_dot
    dx(4) = a;                         % v_dot
    dx(5) = q;                         % theta_dot
    dx(6) = r;                         % psi_dot
end
