function J_sum_gimbal = Cost_Gimbal(uav,gimbal_series,TAR,UAV)
    
    JD=0;
    N=5;  %uav.param_GA.gene_length;
    uav_predict=uav;
    %目标点和预测点在视场中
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
    % JD=JD/N;
    
    % 视场趋向覆盖高目标存在概率区域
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

    % 视野重叠区域要小
    J10=0;
    if ellipse_value(1)<1  %目标在视野中才会考虑重叠的问题，否则以跟住为主
        co_flag=false;
        for i=1:size(UAV,2)
            if i==uav.index
                continue
            end
            %同伴判断
            if uav.TAR_id==UAV(i).TAR_id && uav.TAR_id~=0
                [~,coverage_mask_teammate(:,:,i)] = gimbal_vision_coverage(UAV(i));
                co_flag=true;
            end
        end
        if co_flag
            for k=1:N        
                    % 计算重叠掩码
                    for i=1:size(UAV,2)
                        if i==uav.index  %去掉自己
                            continue
                        end
                        %同伴判断
                        if uav.TAR_id==UAV(i).TAR_id && uav.TAR_id~=0
                            overlap_mask(:,:,i)=coverage_mask_teammate(:,:,i)&coverage_mask(:,:,k);
                        end
                    end

                    % 计算重叠网格数量
                    overlap_grids = sum(overlap_mask,"all");

                    % 计算重叠面积
                    grid_area = uav.map_grid_size^2; % 5x5=25平方米
                    overlap_area = overlap_grids * grid_area;

                    J10=J10+overlap_area;
            end
        end
    end

    %视野平滑性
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

    
    %% 创建或获取模糊逻辑系统
    persistent weight_gimbal;
    if isempty(weight_gimbal)
        weight_gimbal = GimbalWeightFIS();
    end

    % 计算态势指标
    target_dist = norm([uav.x - TAR.x, uav.y - TAR.y]);
    [~,~,~,target_vel] = cal_Acceleration(TAR.history_position(end-2:end,:));
    coop_uavs = count_cooperative_uavs(uav, UAV);  %协同无人机数量
    prob_mass = calculate_prob_mass(uav,covered_grids_1);  %计算目标存在概率质量
    if ellipse_value(1)==0
        tracking_quality=1;
    else
        tracking_quality = 0.6/ellipse_value(1);  %计算跟踪质量，接近1质量好
    end

    % 调整权重
    [w_target, w_prob, w_overlap, w_smooth] = weight_gimbal.adjust_weights(...
        target_dist, target_vel(2), coop_uavs, prob_mass, tracking_quality);

    % 应用权重计算总代价
    J_sum_gimbal = w_target * JD - w_prob * J9 + w_overlap * J10 + w_smooth * J_smooth;
    % J_sum_gimbal = 3*JD-J9+J10;
end

%% 功能函数
function coop_uavs = count_cooperative_uavs(uav, UAV)
    % 计算协同无人机数量
    coop_uavs = 0;
    for i = 1:size(UAV,2)
        if i ~= uav.index && UAV(i).TAR_id == uav.TAR_id && UAV(i).TAR_id ~= 0
            coop_uavs = coop_uavs + 1;
        end
    end
end

function prob_mass = calculate_prob_mass(uav,covered_grids)
    % 计算目标存在概率质量
    % 这里使用高概率区域的总概率质量
    high_prob_threshold = 0.7; % 高概率阈值
    high_prob_mask=0;

    for i=1:size(covered_grids,1)
            detect_xg=covered_grids(i,1);                                
            detect_yg=covered_grids(i,2);
            high_prob_mask(i)=uav.proba(detect_xg,detect_yg)>high_prob_threshold;
    end
    prob_mass = sum(high_prob_mask) / size(covered_grids,1);
    
    % 确保在[0,1]范围内
    prob_mass = min(max(prob_mass, 0), 1);
end
