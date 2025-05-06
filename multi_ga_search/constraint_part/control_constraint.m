%**********************************************************************************************************************************
% Discription:control input max & min def
% Author: laotoudadianhua22
%**********************************************************************************************************************************
function [a_max,a_min,q_max,q_min,r_max,r_min] = control_constraint(property)
a_max=property.uav.acc_lim(2); a_min=property.uav.acc_lim(1);
q_max=0;q_min=0;
r_coef=1;
r_max=r_coef*property.uav.yaw_rate_lim(2);r_min=r_coef*property.uav.yaw_rate_lim(1);
end

