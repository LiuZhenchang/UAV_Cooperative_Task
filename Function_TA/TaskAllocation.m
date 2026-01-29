%*******************************************************************************************
% Function: TaskAllocation
% Description: Allocate UAV tasks to target tracking based on UAV cost function values.
%              This function assigns available UAVs to track a specific target while considering
%              obstacle avoidance, altitude constraints, and required tracking numbers.
%              It uses a cost-based optimization approach to select the most suitable UAVs.
% Input:      UAV - UAV structure array
% Input:      TAR - Target structure array
% Input:      tar_id - Target ID to allocate
% Input:      OBS - Obstacle structure array
% Input:      expected_track_num - Expected number of UAVs needed for tracking
% Output:     UAV - Updated UAV structure array with allocated tasks
%*******************************************************************************************

function UAV = TaskAllocation(UAV,TAR,tar_id,OBS,expected_track_num) 

tar=TAR(tar_id);

% Allocate UAV tasks based on UAV cost function values
for i=1:size(UAV,2)
    if UAV(i).TAR_id==0
        J7 = sum(abs((UAV(i).x-tar.x).^2+(UAV(i).y-tar.y).^2-100));  % Airspace around UAV with radius 10 meters
        JC = J_C(UAV(i), [UAV(i).xg UAV(i).yg]);
        JD = ((UAV(i).z-150).^2);
        tar_pred.ypred=tar.y;
        tar_pred.xpred=tar.x;
        J_ob=J_obstacle(tar_pred,[UAV(i).x UAV(i).y UAV(i).z],OBS);

        % Parameters take average values from tracking process: rotor: 3.18 1.2 1.78 0.64, fixed-wing: 3.76 1.2 1.8 0.64
        obj_value(i) = 3.18*J7 +1.2*JD-1.78*JC+0.64*J_ob;
    else
        obj_value(i)=2e9;  % UAVs with existing tasks, try not to assign targets
        if UAV(i).TAR_id==tar_id  % In task reallocation, UAVs already tracking this target continue tracking
            expected_track_num=expected_track_num-1;
        end
    end
end

% Design allocation method
while expected_track_num>0
    for i=1:expected_track_num
        distance_matrix(i,:)=obj_value;
    end
    
    tar_result=matchpairs(distance_matrix,1e9,'min');  % Use MATLAB built-in Hungarian algorithm to solve linear task allocation
    
    if expected_track_num==size(tar_result,1)
        for i=1:expected_track_num
            UAV(tar_result(i,2)).TAR_id=tar_id;
            % UAV(tar_result(i,2)).TAR_vel_estimated=vel_magnitude;
        end
        
        for i=1:size(UAV,2)
            UAV(i).target_info(tar_id,4)=1;
        end
        break
    end
    
    expected_track_num=expected_track_num-1;
end

if expected_track_num==0
    warning('Allocation failed');
    for i=1:size(UAV,2)
        UAV(i).target_info(tar_id,1)=0;
    end
end

end