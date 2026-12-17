%*******************************************************************************************
% Function: Cost_Gimbal
% Description: Compute the cost function for gimbal control during target tracking.
%              The cost includes target tracking error, coverage of high probability areas,
%              field of view overlap with teammates, and gimbal movement smoothness.
%              Weights for these components are adjusted by a fuzzy inference system.
% Input:      uav - UAV structure containing current state and prediction
% Input:      gimbal_series - Series of gimbal angles (Nx3: [phi, theta, psi] for N steps)
% Input:      TAR - Target structure with predicted positions (xpred, ypred)
% Input:      UAV - Array of all UAV structures
% Output:     J_sum_gimbal - Total gimbal control cost
% Output:     J_G1 - Target tracking cost component
% Output:     J_G2 - High probability area coverage cost component
% Output:     J_G3 - Field of view overlap cost component
% Output:     J_G4 - Gimbal smoothness cost component
%*******************************************************************************************

function [J_sum_gimbal,J_G1,J_G2,J_G3,J_G4] = Cost_Gimbal(uav,gimbal_series,TAR,UAV)
    
    JD=0;
    N=5;  %uav.param_GA.gene_length;
    uav_predict=uav;
    %Target point and prediction point in the field of view
    for k = 1:N
        uav_predict.phi_g=gimbal_series(k,1);
        uav_predict.theta_g=gimbal_series(k,2);
        uav_predict.psi_g=gimbal_series(k,3);
        uav_predict.x=uav.predict_pos(k,1);
        uav_predict.y=uav.predict_pos(k,2);
        uav_predict.z=uav.predict_pos(k,3);
        uav_predict.theta=uav.predict_theta(k); 
        uav_predict.yaw=uav.predict_yaw(k); 
        [~,~,shifta(k),shiftb(k),A(k),B(k),C(k)]=ellipse_cal(uav_predict);
        ellipse_center_x_world = uav_predict.x + shifta(k);
        ellipse_center_y_world = uav_predict.y + shiftb(k);
        rel_x = TAR.xpred(k) - ellipse_center_x_world;
        rel_y = TAR.ypred(k) - ellipse_center_y_world;
        ellipse_value(k) = A(k) * rel_x^2 + B(k) * rel_x * rel_y + C(k) * rel_y^2;
        JD = JD + ellipse_value(k) + 0.4*(rel_x^2 + rel_y^2);
    end
    
    % The field of view tends to cover areas with a high probability of target presence.
    J9=0;
    for k=1:N
        uav_predict.phi_g=gimbal_series(k,1);
        uav_predict.theta_g=gimbal_series(k,2);
        uav_predict.psi_g=gimbal_series(k,3);
        uav_predict.x=uav.predict_pos(k,1);
        uav_predict.y=uav.predict_pos(k,2);
        uav_predict.z=uav.predict_pos(k,3);
        uav_predict.theta=uav.predict_theta(k); 
        uav_predict.yaw=uav.predict_yaw(k);
        [covered_grids,coverage_mask(:,:,k)] = gimbal_vision_coverage(uav_predict);
        if k==1
            covered_grids_1=covered_grids;
        end
        for i=1:size(covered_grids,1)
            detect_xg=covered_grids(i,1);                                
            detect_yg=covered_grids(i,2);
            J9=J9+uav.proba(detect_xg,detect_yg);
        end
    end

    % The area of ​​visual overlap should be small.
    J10=0;
    if ellipse_value(1)<1  
        co_flag=false;
        for i=1:size(UAV,2)
            if i==uav.index
                continue
            end
            %Peer judgment
            if uav.TAR_id==UAV(i).TAR_id && uav.TAR_id~=0
                [~,coverage_mask_teammate(:,:,i)] = gimbal_vision_coverage(UAV(i));
                co_flag=true;
            end
        end
        if co_flag
            for k=1:N        
                    % Calculate the overlap mask
                    for i=1:size(UAV,2)
                        if i==uav.index 
                            continue
                        end
                        %Peer judgment
                        if uav.TAR_id==UAV(i).TAR_id && uav.TAR_id~=0
                            overlap_mask(:,:,i)=coverage_mask_teammate(:,:,i)&coverage_mask(:,:,k);
                        end
                    end

                    % Calculate the number of overlapping grids
                    overlap_grids = sum(overlap_mask,"all");

                    % Calculate the overlapping area
                    grid_area = uav.map_grid_size^2; 
                    overlap_area = overlap_grids * grid_area;

                    J10=J10+overlap_area;
            end
        end
    end

    %visual field smoothness
    J_smooth=0;
    for k=1:N
        if k==1
            phi_g_rate(k)=gimbal_series(k,1)-uav.phi_g;
            theta_g_rate(k)=gimbal_series(k,2)-uav.theta_g;
            psi_g_rate(k)=gimbal_series(k,3)-uav.psi_g;
        else
            phi_g_rate(k)=gimbal_series(k,1)-gimbal_series(k-1,1);
            theta_g_rate(k)=gimbal_series(k,2)-gimbal_series(k-1,2);
            psi_g_rate(k)=gimbal_series(k,3)-gimbal_series(k-1,3);
        end
    end
    J_smooth=sum([phi_g_rate,theta_g_rate,psi_g_rate].^2);

    
    %% Fuzzy logic
    persistent weight_gimbal;
    if isempty(weight_gimbal)
        weight_gimbal = GimbalWeightFIS();
    end

    % Calculate situation indicators
    target_dist = norm([uav.x - TAR.x, uav.y - TAR.y]);
    [~,~,~,target_vel] = cal_Acceleration(TAR.history_position(end-2:end,:));
    coop_uavs = count_cooperative_uavs(uav, UAV);  %Number of collaborative drones
    prob_mass = calculate_prob_mass(uav,covered_grids_1);  %Calculate the probability mass of the target existence
    if ellipse_value(1)==0
        tracking_quality=1;
    else
        tracking_quality = 0.6/ellipse_value(1);  %Calculate the tracking quality; a value close to 1 indicates good quality.
    end

    % Adjust weights
    [w_target, w_prob, w_overlap, w_smooth] = weight_gimbal.adjust_weights(...
        target_dist, target_vel(2), coop_uavs, prob_mass, tracking_quality);

    J_G1=w_target * JD;
    J_G2=- w_prob * J9;
    J_G3=w_overlap * J10;
    J_G4=w_smooth * J_smooth;
    J_sum_gimbal = J_G1 + J_G2 + J_G3 + J_G4;
end

%% Auxiliary function
function coop_uavs = count_cooperative_uavs(uav, UAV)
    % Calculate the number of collaborative drones
    coop_uavs = 0;
    for i = 1:size(UAV,2)
        if i ~= uav.index && UAV(i).TAR_id == uav.TAR_id && UAV(i).TAR_id ~= 0
            coop_uavs = coop_uavs + 1;
        end
    end
end

function prob_mass = calculate_prob_mass(uav,covered_grids)
    % Calculate the probability mass of the target existence
    high_prob_threshold = 0.7; 
    high_prob_mask=0;

    for i=1:size(covered_grids,1)
            detect_xg=covered_grids(i,1);                                
            detect_yg=covered_grids(i,2);
            high_prob_mask(i)=uav.proba(detect_xg,detect_yg)>high_prob_threshold;
    end
    prob_mass = sum(high_prob_mask) / size(covered_grids,1);
    
    % Ensure within the range [0,1]
    prob_mass = min(max(prob_mass, 0), 1);
end
