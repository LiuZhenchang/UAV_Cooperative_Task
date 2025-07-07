%**********************************************************************************
% Discription:  Calculate action sequence of UAVs based on PSO algorithm
%***********************************************************************************
function [best_individual,uav] = UAV_PSO_tracking(UAV,i,TAR,property,map,OBS,time)
    %% Para def
    uav=UAV(i);
    tar=TAR(uav.TAR_id);
    N=15;
    
    % control constraint def
    a_min=property.uav.acc_lim(1); a_max=property.uav.acc_lim(2);
    q_min=property.uav.pitch_rate_lim(1); q_max=property.uav.pitch_rate_lim(2);
    r_min=property.uav.yaw_rate_lim(1); r_max=property.uav.yaw_rate_lim(2);
    
    % state constraint def
    state_limits.x_lim = [map.x_min, map.x_max];
    state_limits.y_lim = [map.y_min, map.y_max];
    state_limits.z_lim = [map.z_min, map.z_max];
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
    fitnessFunc = @(individual) constrained_fitness(individual, uav, N,tar, state_limits, obs_pos, obs_r, penalty_factor,map,time);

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
function fitness = constrained_fitness(individual, uav, N, tar, state_limits, obs_pos, obs_r, penalty_factor,map,time)
    
    results = evaluate_individual(individual, uav, N, tar, state_limits, obs_pos, obs_r,map,time);
    
    % constraint violation cal
    constraint_violation = sum(max(0, results.c));
    
    % cost cal
    fitness = results.cost + penalty_factor * constraint_violation;
end

%% 
function results = evaluate_individual(individual, uav, N, tar, state_limits, obs_pos, obs_r,map,time)
    [~, yaw_series, ~, xyz, v_series, pitch_series] = Generate_Route_continous(uav, individual, N);
    tar_pred=TAR_update(tar,map,N,time);
    xy_series = xyz(:, 1:2);
    JA = sum((xy_series(:,1)-tar_pred.x_pred).^2+(xy_series(:,2)-tar_pred.y_pred).^2);
    JC = J_C(uav, xy_series);
    JD=-8e-1*(sum((xyz(:,3)-150).^2));
    obj_value = -3*JA + 0.1*JC+JD;
    results.cost = -obj_value; 

    % constraint cal
    [results.c, results.ceq] = vectorized_constraints(N, xyz, v_series, pitch_series, yaw_series, state_limits, obs_pos, obs_r, uav);
end

%% Constraint function def
function [c, ceq] = vectorized_constraints(~, xyz, v_series, pitch_series, yaw_series, limits, obs_pos, obs_r, ~)
    % state_constraint cal
    c = 100*[
        max(v_series - limits.v_lim(2), 0)/(limits.v_lim(2)-5);
        max(5 - v_series, 0)/(limits.v_lim(2)-5);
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