%*******************************************************************************************
% Function: check_trigger_conditions_search
% Description: Check various trigger conditions for UAV decision-making during search phase.
%              Determines when the UAV should replan its trajectory based on time, probability,
%              collision avoidance, boundary constraints, or assistance requests.
% Input:      i - Index of current UAV in UAV array
% Input:      UAV - Array of UAV structures containing all UAV information
% Output:     trigger_flag - Boolean flag indicating whether trigger conditions are met
% Output:     trigger_type - String describing the type of trigger condition
%*******************************************************************************************

function [trigger_flag, trigger_type] = check_trigger_conditions_search(i,UAV)
    
    trigger_flag = false;
    trigger_type = 'none';
    uav=UAV(i);

% When trigger occurs, all flags should be initialized
    % Condition 0: First trigger
    if uav.trigger_interval_step==0
        trigger_flag = true;
        trigger_type = 'first';
    end
    
    % Condition 1: Forced time trigger (safety mechanism)
    if uav.trigger_interval_step >= uav.param_GA.gene_length
        trigger_flag = true;
        trigger_type = 'time_forced';
    end
    
    % Condition 2: Trigger when high probability area is found (implies cooperative search trigger)
    if uav.max_proba>0.5
        trigger_flag = true;
        trigger_type = 'high_tar_probability';
    end
    uav.max_proba=0;

    % Condition 3: Collision avoidance trigger
    if J_C_trig(uav)
        trigger_flag = true;
        trigger_type = 'APF';
    end

    % Condition 4: Exceed map boundary
    if uav.boundary_flag==1
        trigger_flag = true;
        trigger_type = 'boundary';
    end
    uav.boundary_flag=0;

    % Condition 5: Support trigger
    if uav.TAR_id~=0
        trigger_flag = true;
        trigger_type = 'assistance';
    end

end