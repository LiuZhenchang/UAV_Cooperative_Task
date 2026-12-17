%**********************************************************************************
% Discription:  Calculate action sequence of UAVs based on PSO algorithm
%***********************************************************************************
function [best_individual,uav] = UAV_PSO_tracking(UAV,i,TAR,property,map,OBS,time)

uav=UAV(i);    
tar=TAR(uav.TAR_id);

%% Adjust objective weights using fuzzy logic
    persistent track_adapter;
    if isempty(track_adapter)
        track_adapter=EnhancedUAVPathWeightFIS();
    end
    % Compute the adjusted weights with the fuzzy inference system.
    adjusted_weights = track_adapter.adjust_weights(UAV, i, tar, OBS,property); 
    % adjusted_weights=0;

    %% Para def
    N=5;  %uav.param_GA.gene_length;
    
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
    [position_series, yaw_series, ~, xyz, v_series, pitch_series,u_for_uav]=Generate_Route_continous(uav,best_individual,N);
    uav.xr=xyz(1,1);
    uav.yr=xyz(1,2);
    uav.zr=xyz(1,3);
    uav.vel_r=v_series(1);
    uav.theta_r=pitch_series(1);
    uav.yaw_r=yaw_series(1);
    uav.predict_pos=xyz;
    uav.predict_theta=pitch_series;
    uav.predict_yaw=yaw_series;

    tar_pred=TAR_update(tar,map,N,time);
    xy_series = xyz(:, 1:2);
    J7 = sum(abs((xy_series(:,1)-tar.xpred(:)).^2+(xy_series(:,2)-tar.ypred(:)).^2-100));  % Penalize deviations from a horizontal target distance of 10 m.
    JC = J_C(uav, position_series);  % Inter-UAV collision avoidance
    JD= (sum((xyz(:,3)-150).^2));  % Altitude regulation
    J_ob=J_obstacle(tar_pred,xyz,OBS);  % Penalize obstacles that block the line of sight to the target.
    J_energy=sum(u_for_uav.^2,'all');  % Control effort cost
    J_co_view=J_cooperative_view(uav,UAV,xy_series,tar_pred,N);  % Cooperative viewing coverage

    [~, ~,~,vel_magnitude] = cal_Acceleration(tar.history_position(end-2:end,:));
    J_vel=sum((v_series-vel_magnitude(2)).^2);  % Speed matching
    
    uav.co_wei_record(7,time.step)=adjusted_weights.track*J7;
    uav.co_wei_record(3,time.step)=-adjusted_weights.collision*JC;
    uav.co_wei_record(6,time.step)=adjusted_weights.altitude*JD;
    uav.co_wei_record(8,time.step)=adjusted_weights.vision*J_ob;
    uav.co_wei_record(9,time.step)=adjusted_weights.energy*J_energy;
    uav.co_wei_record(10,time.step)=adjusted_weights.co_view*J_co_view;
    uav.co_wei_record(11,time.step)=adjusted_weights.velocity*J_vel;


end

%% Cost def
function fitness = constrained_fitness(individual, uav, N, tar, state_limits, OBS, penalty_factor,map,time, obs_pos, obs_r,adjusted_weights,UAV)
    
    results = evaluate_individual(individual, uav, N, tar, state_limits, OBS,map,time, obs_pos, obs_r,adjusted_weights,UAV);
    
    % constraint violation cal
    constraint_violation = sum(max(0, results.c));
    
    % cost cal
    fitness = results.cost + penalty_factor * constraint_violation;
end

%% Evaluate the tracking fitness function
function results = evaluate_individual(individual, uav, N, tar, state_limits, OBS,map,time, obs_pos, obs_r, adjusted_weights,UAV)
    [position_series, yaw_series, ~, xyz, v_series, pitch_series,u_for_uav] = Generate_Route_continous(uav, individual, N);
    tar_pred=TAR_update(tar,map,N,time);
    xy_series = xyz(:, 1:2);
    % [ rel_xy ] = ReferenceTrajectory(time.step,'c',-1,-1,-1,N,uav.index); 
    J7 = sum(abs((xy_series(:,1)-tar.xpred(:)).^2+(xy_series(:,2)-tar.ypred(:)).^2-100));  % Penalize deviations from a horizontal target distance of 10 m.
    JC = J_C(uav, position_series);  % Inter-UAV collision avoidance
    JD= (sum((xyz(:,3)-150).^2));  % Altitude regulation
    J_ob=J_obstacle(tar_pred,xyz,OBS);  % Penalize obstacles that block the line of sight to the target.
    J_energy=sum(u_for_uav.^2,'all');  % Control effort cost
    J_co_view=J_cooperative_view(uav,UAV,xy_series,tar_pred,N);  % Cooperative viewing coverage

    [~, ~,~,vel_magnitude] = cal_Acceleration(tar.history_position(end-2:end,:));
    J_vel=sum((v_series-vel_magnitude(2)).^2);  % Speed matching
    J_angle_vel=0;  % Initialize the cost for orbiting the target.
    tar_pos_est_vel=[tar.history_position(end-2:end,:);[tar.xpred(:),tar.ypred(:)]];  % Combine past and predicted target positions to estimate target velocity.
    if vel_magnitude(2)<state_limits.v_lim(1) && vel_magnitude(2)<uav.vel
        J_vel=sum((v_series-state_limits.v_lim(1)).^2);

        rel_pos=[xyz(:,1)-tar.xpred(:),xyz(:,2)-tar.ypred(:)];
        
        for cir_i=1:N
            [~, ~,vel_estimated_tar,~] = cal_Acceleration(tar_pos_est_vel(cir_i+1:cir_i+3,:));
            circum_vel(cir_i,:)=v_series(cir_i)*[cos(pitch_series(cir_i))*cos(yaw_series(cir_i)),cos(pitch_series(cir_i))*cos(yaw_series(cir_i))]-vel_estimated_tar(2,:);  % Velocity relative to the target during orbiting
            circum_vel_mag(cir_i)=norm(circum_vel(cir_i,:));            
            rel_dist=norm(rel_pos(cir_i));
            circum_angle_vel_expected(cir_i)=circum_vel_mag(cir_i)/rel_dist;
        end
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
        J_angle_vel=sum((angle_diff(:)-circum_angle_vel_expected(:)).^2);
    end
    obj_value = -adjusted_weights.track*J7 -adjusted_weights.altitude*JD+adjusted_weights.collision*JC-adjusted_weights.vision*J_ob-adjusted_weights.circular*J_angle_vel-adjusted_weights.velocity*J_vel-adjusted_weights.energy*J_energy-adjusted_weights.co_view*J_co_view;
    results.cost = -obj_value;   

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