%*******************************************************************************************
% Function: cal_manuver_num
% Description: Calculate the expected number of UAVs required for tracking based on target
%              maneuverability assessment. This function evaluates target motion characteristics
%              (velocity, acceleration, curvature) to determine appropriate tracking resources.
% Input:      TAR - Target structure array
% Input:      tar_id - ID of target to evaluate
% Output:     expected_track_num - Expected number of UAVs needed for tracking (1, 2, or 3)
%*******************************************************************************************

function expected_track_num=cal_manuver_num(TAR,tar_id)

    %% Determine number of UAVs needed for tracking
    tar=TAR(tar_id);
    
    N = size(tar.history_position, 1);
    if N < 3
        warning('Less than 3 trajectory points, unable to calculate curvature');
        return;
    end
    
    % First calculate maneuverability, then determine required number based on maneuverability
    [~, acceleration_magnitude,~,vel_magnitude] = cal_Acceleration(tar.history_position(end-2:end,:));
    curvature = calculateCurvature(tar.history_position(end-2:end,:));
    value1 = adaptive_threshold(vel_magnitude,1);
    value2 = adaptive_threshold(acceleration_magnitude,2);
    value3 = adaptive_threshold(curvature,3);  
    
    weight1=2/3;
    weight2=1/6;
    weight3=1/6;
    
    flexibility_tar=weight1*value1+weight2*value2+weight3*value3;  % Target maneuverability quantification
    flexibility_tar=flexibility_tar(2);
    
    if flexibility_tar<0.45
        expected_track_num=1;
    elseif flexibility_tar<0.58
        expected_track_num=2;
    else
        expected_track_num=3;
    end

end