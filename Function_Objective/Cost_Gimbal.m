function JD = Cost_Gimbal(uav,gimbal_series,TAR)
    JD=0;
    N=uav.param_GA.gene_length;
    uav_predict=uav;
    for i = 1:N
        uav_predict.x=uav.xr;                                 % predictive state sequence in grid x-coordinate
        uav_predict.y=uav.yr;                                 % predictive state sequence in grid y-coordinate
        uav_predict.z=uav.zr; 
        uav_predict.theta=uav.theta_r; 
        uav_predict.yaw=uav.yaw_r;                                        % predictive yaw sequence 
        uav_predict.phi_g=gimbal_series(i,1);
        uav_predict.theta_g=gimbal_series(i,2);
        uav_predict.psi_g=gimbal_series(i,3);
        [~,~,shifta,shiftb,A,B,C]=ellipse_cal(uav_predict);
        ellipse_center_x_world = uav_predict.x + shifta;
        ellipse_center_y_world = uav_predict.y + shiftb;
        rel_x = TAR.x - ellipse_center_x_world;
        rel_y = TAR.y - ellipse_center_y_world;
        ellipse_value = A * rel_x^2 + B * rel_x * rel_y + C * rel_y^2;
        JD = JD + ellipse_value + 0.1*(rel_x^2 + rel_y^2);
    end
    % JD=JD/N;
end

