%**********************************************************************************************************************************
% Discription:state max & min def
% Author: laotoudadianhua22
%**********************************************************************************************************************************
function [x_max,x_min,y_max,y_min,z_max,z_min,v_max,v_min,theta_max,theta_min,psi_max,psi_min] = state_constraint(map,property)
x_min = map.x_min; x_max = map.x_max;       
y_min = map.y_min; y_max = map.y_max;
z_min = 0;  z_max = 200;
v_min = property.uav.vel_lim(1);  v_max =property.uav.vel_lim(2);         
theta_min = -pi/12; theta_max =pi/12;
psi_coef=1;
psi_min = psi_coef*property.uav.yaw_lim(1);  psi_max =psi_coef*property.uav.yaw_lim(2);   
end

