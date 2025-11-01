function [ai,bi,shifta,shiftb,A,B,C]=ellipse_cal(uav)
% para def
%uav
z=max(uav.z,10);
theta_u=uav.theta;
psi_u=uav.yaw;

%gimbal
phi_g=uav.phi_g;
theta_g=uav.theta_g;
psi_g=uav.psi_g;
HFOV_rad=uav.HFOV;
VFOV_rad=uav.VFOV;

%ellipse para cal
ai=0.5*(z*tan(theta_g+theta_u+VFOV_rad/2)-z*tan(theta_g+theta_u-VFOV_rad/2));
bi=0.5*(z*tan(phi_g+HFOV_rad/2)-z*tan(phi_g-HFOV_rad/2));
shifta=ai+z*tan(theta_g+theta_u-VFOV_rad/2);
shiftb=bi+z*tan(phi_g-HFOV_rad/2);
A=(cos(psi_u+psi_g)^2)/(ai^2)+(sin(psi_u+psi_g)^2)/(bi^2);
B=(2*cos(psi_g+psi_u)*sin(psi_g+psi_u))*((1/(ai^2))-(1/(bi^2)));
C=(cos(psi_u+psi_g)^2)/(bi^2)+(sin(psi_u+psi_g)^2)/(ai^2);
end

