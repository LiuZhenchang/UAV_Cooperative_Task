%*******************************************************************************************
% Function: check_trigger_conditions_track
% Description: Check various trigger conditions for UAV decision-making during tracking phase.
%              Determines when the UAV should replan its trajectory while tracking a target
%              based on time, collision avoidance, boundary constraints, and field of view limits.
% Input:      i - Index of current UAV in UAV array
% Input:      UAV - Array of UAV structures containing all UAV information
% Output:     trigger_flag - Boolean flag indicating whether trigger conditions are met
% Output:     trigger_type - String describing the type of trigger condition
%*******************************************************************************************

function [trigger_flag, trigger_type] = check_trigger_conditions_track(i,UAV)
    
    trigger_flag = false;
    trigger_type = 'none';
    uav=UAV(i);

    % Condition 0: First trigger
    if uav.trigger_interval_step_track==0
        trigger_flag = true;
        trigger_type = 'first';
    end
    
    % Condition 1: Time forced trigger
    if uav.trigger_interval_step_track >= uav.param_GA.gene_length
        trigger_flag = true;
        trigger_type = 'time_forced';
    end

    % Condition 2: Collision avoidance trigger
    if J_C_trig(uav)
        trigger_flag = true;
        trigger_type = 'APF';
    end

    % Condition 3: Beyond map boundary
    if uav.boundary_flag==1
        trigger_flag = true;
        trigger_type = 'boundary';
    end
    uav.boundary_flag=0;

    % Condition 4: Target at the edge of the field of view
    if uav.ellipse_value>0.6
        trigger_flag = true;
        trigger_type = 'gimbal_field';
    end

end