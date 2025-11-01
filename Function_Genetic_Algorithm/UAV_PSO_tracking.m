%**********************************************************************************
% Discription:  Calculate action sequence of UAVs based on PSO algorithm
%***********************************************************************************
function [best_individual,uav] = UAV_PSO_tracking(UAV,i,TAR,property,map,OBS,time)

uav=UAV(i);    
tar=TAR(uav.TAR_id);

%% 模糊权重调整
    persistent fuzzy_adapter;
    if isempty(fuzzy_adapter)
        fuzzy_adapter=FuzzyMPCWeightAdapter2();
    end
    % 通过模糊逻辑得到被调整的权重
    adjusted_weights = fuzzy_adapter.adjust_weights(UAV, i, tar, OBS); 
    % adjusted_weights=0;

    %% Para def
    N=5;
    
    % control constraint def
    a_min=property.uav.acc_lim(1); a_max=property.uav.acc_lim(2);
    q_min=property.uav.pitch_rate_lim(1); q_max=property.uav.pitch_rate_lim(2);
    r_min=property.uav.yaw_rate_lim(1); r_max=property.uav.yaw_rate_lim(2);
    
    % state constraint def
    state_limits.x_lim = [map.x_min, map.x_max];
    state_limits.y_lim = [map.y_min, map.y_max];
    state_limits.z_lim = [130, 170];
    state_limits.v_lim = property.uav.vel_lim;
    state_limits.theta_lim = property.uav.pitch_lim;
    state_limits.yaw_lim = property.uav.yaw_lim;

    % OBS data pre-processing
    if ~isempty(OBS)
        obs_pos = [OBS.x; OBS.y]'; 
        obs_r = [OBS.r]';        
    else
        obs_pos = [];
        obs_r = [];
    end

    %% PSO Problem def
    lb = repmat([a_min, q_min, r_min], 1, N);
    ub = repmat([a_max, q_max, r_max], 1, N);
    
    % options def
    options = optimoptions('particleswarm', ...
        'Display', 'off', ...          
        'SwarmSize', 10, ...            
        'MaxIterations',50, ...         
        'UseParallel', false, ...        
        'InertiaRange', [0.5 1.5], ...  
        'SelfAdjustmentWeight', 1, ... 
        'SocialAdjustmentWeight', 3, ... 
        'FunctionTolerance', 0.001);    
    
    % constraint penalty factor def
    penalty_factor = 1e3; 
    
    % 
    fitnessFunc = @(individual) constrained_fitness(individual, uav, N,tar, state_limits, OBS, penalty_factor,map,time, obs_pos, obs_r,adjusted_weights,UAV);

    %% PSO optimization
    [best_individual, ~] = particleswarm(fitnessFunc, 3*N, lb, ub, options);
    %% Result cal
    [~,yaw_series,~,xyz,v_series,pitch_series]=Generate_Route_continous(uav,best_individual,1);
    uav.xr=xyz(1);
    uav.yr=xyz(2);
    uav.zr=xyz(3);
    uav.vel_r=v_series(1);
    uav.theta_r=pitch_series(1);
    uav.yaw_r=yaw_series(1);
end

%% Cost def
function fitness = constrained_fitness(individual, uav, N, tar, state_limits, OBS, penalty_factor,map,time, obs_pos, obs_r,adjusted_weights,UAV)
    
    results = evaluate_individual(individual, uav, N, tar, state_limits, OBS,map,time, obs_pos, obs_r,adjusted_weights,UAV);
    
    % constraint violation cal
    constraint_violation = sum(max(0, results.c));
    
    % cost cal
    fitness = results.cost + penalty_factor * constraint_violation;
end

%% 跟踪阶段的适应度函数值计算
function results = evaluate_individual(individual, uav, N, tar, state_limits, OBS,map,time, obs_pos, obs_r, adjusted_weights,UAV)
    [~, yaw_series, ~, xyz, v_series, pitch_series,u_for_uav] = Generate_Route_continous(uav, individual, N);
    tar_pred=TAR_update(tar,map,N,time);
    xy_series = xyz(:, 1:2);
    % [ rel_xy ] = ReferenceTrajectory(time.step,'c',-1,-1,-1,N,uav.index);
    % J7 = sum((xy_series(:,1)-tar_pred.x_pred-rel_xy(:,1)).^2+(xy_series(:,2)-tar_pred.y_pred-rel_xy(:,2)).^2);  
    J7 = sum(abs((xy_series(:,1)-tar.x).^2+(xy_series(:,2)-tar.y).^2-100));  %无人机周围10m的空域
    JC = J_C(uav, xy_series);  %机间避撞
    JD= (sum((xyz(:,3)-150).^2));  %高度保持
    J_ob=J_obstacle(tar_pred,xyz,OBS);  %障碍物不阻碍视线
    J_energy=sum(u_for_uav.^2,'all');  %能量效率代价
    J_co_view=J_cooperative_view(uav,UAV,xy_series,tar_pred,N);  %协同视角覆盖

    [~, ~,vel_estimated_tar,vel_magnitude] = cal_Acceleration(tar.history_position(end-2:end,:));
    J_vel=sum((v_series-vel_magnitude(2)).^2);  %速度一致性
    J_angle_vel=0;  %环航跟踪目标
    if vel_magnitude(2)<state_limits.v_lim(1) && vel_magnitude(2)<uav.vel
        J_vel=sum((v_series-state_limits.v_lim(1)).^2);
        circum_vel=v_series(1)*[cos(uav.theta)*cos(uav.yaw),cos(uav.theta)*cos(uav.yaw)]-vel_estimated_tar(2,:);  %环绕速度
        circum_vel=norm(circum_vel);
        rel_pos=[uav.x-tar.x,uav.y-tar.y];
        rel_dist=norm(rel_pos);
        circum_angle_vel_expected=circum_vel/rel_dist;
        rel_pos_prev=[xy_series(:,1)-tar_pred.xpred,xy_series(:,2)-tar_pred.ypred];

        rel_angle=atan2(rel_pos(2),rel_pos(1));
        for i=1:N
            rel_angle_prev(i)=atan2(rel_pos_prev(i,2),rel_pos_prev(i,1));
            if i==1
                angle_diff(i) = angdiff(rel_angle_prev(i), rel_angle);
            else
                angle_diff(i) = angdiff(rel_angle_prev(i), rel_angle_prev(i-1));
            end
        end
        J_angle_vel=sum((angle_diff(:)-circum_angle_vel_expected).^2);
    end
    obj_value = -adjusted_weights.track*J7 -adjusted_weights.altitude*JD+adjusted_weights.collision*JC-adjusted_weights.vision*J_ob-2*J_angle_vel-8*J_vel-J_energy-100*J_co_view;
    % obj_value = -3*J7 -0.8*JD-2*J_angle_vel-J_vel+0.2*JC-1*J_ob;
    results.cost = -obj_value; 
    % if J_ob~=0
    %     1
    % end   

    % constraint cal
    [results.c, results.ceq] = vectorized_constraints(N, xyz, v_series, pitch_series, yaw_series, state_limits, obs_pos, obs_r, uav);
end

%% Constraint function def
function [c, ceq] = vectorized_constraints(~, xyz, v_series, pitch_series, yaw_series, limits, obs_pos, obs_r, ~)
    % state_constraint cal
    c = 100*[
        max(v_series - limits.v_lim(2), 0)/(limits.v_lim(2)-5);
        max(limits.v_lim(1) - v_series, 0)/(limits.v_lim(1)-5);
        max(pitch_series - limits.theta_lim(2), 0)/(limits.theta_lim(2)-limits.theta_lim(1));
        max(limits.theta_lim(1) - pitch_series, 0)/(limits.theta_lim(2)-limits.theta_lim(1));
        max(yaw_series - limits.yaw_lim(2), 0)/(limits.yaw_lim(2)-limits.yaw_lim(1));
        max(limits.yaw_lim(1) - yaw_series, 0)/(limits.yaw_lim(2)-limits.yaw_lim(1))
    ];
    
    margin = 100;              
    penalty_strength = 1e4;  

    d_x_min = xyz(:,1) - limits.x_lim(1);
    d_x_max = limits.x_lim(2) - xyz(:,1);
    d_y_min = xyz(:,2) - limits.y_lim(1);
    d_y_max = limits.y_lim(2) - xyz(:,2);
    d_z_min = xyz(:,3) - limits.z_lim(1);
    d_z_max = limits.z_lim(2) - xyz(:,3);
    d_all = [d_x_min, d_x_max, d_y_min, d_y_max, d_z_min, d_z_max];
    min_d = min(d_all, [], 2);

    boundary_penalties = zeros(size(min_d));
    in_margin_indices = (min_d < margin) & (min_d > 0);
    
    if any(in_margin_indices)
        d_in_margin = min_d(in_margin_indices);
        boundary_penalties(in_margin_indices) = penalty_strength * (1./d_in_margin - 1/margin).^2;
    end
    
    out_of_bounds_indices = min_d <= 0;
    if any(out_of_bounds_indices)
        boundary_penalties(out_of_bounds_indices) = 1e9;
    end

    c = [c; boundary_penalties];
 
   

    % OBS avoidance cal
    if ~isempty(obs_pos)
        d_obs = pdist2(xyz(:,1:2), obs_pos);  
        c_obs = max(obs_r' - d_obs, [], 2);   
        c = [c; 1e2*c_obs(:)];
    end
    
    ceq = [];
end