function expected_track_num=cal_manuver_num(TAR,tar_id)

    %% 判断跟踪需要的无人机架数
    tar=TAR(tar_id);
    
    N = size(tar.history_position, 1);
    if N < 3
        warning('轨迹点少于3个，无法计算曲率');
        return;
    end
    
    %先计算机动性，根据机动性确定需要的架数
    [~, acceleration_magnitude,~,vel_magnitude] = cal_Acceleration(tar.history_position(end-2:end,:));
    curvature = calculateCurvature(tar.history_position(end-2:end,:));
    value1 = adaptive_threshold(vel_magnitude,1);
    value2 = adaptive_threshold(acceleration_magnitude,2);
    value3 = adaptive_threshold(curvature,3);  
    
    weight1=1/3;
    weight2=1/3;
    weight3=1/3;
    
    flexibility_tar=weight1*value1+weight2*value2+weight3*value3;  %目标机动性量化
    flexibility_tar=flexibility_tar(2);
    
    if flexibility_tar<0.3
        expected_track_num=1;
    elseif flexibility_tar<0.6
        expected_track_num=2;
    else
        expected_track_num=3;
    end

end