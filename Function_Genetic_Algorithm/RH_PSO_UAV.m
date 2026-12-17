%**********************************************************************************
% Discription:  Calculate action sequence of UAVs based on PSO algorithm
%***********************************************************************************
function [obj_data,uav] = RH_PSO_UAV(map,uav,UAV,OBS,property,tar,time,i)
% fprintf('start solving uav pso...\n');
    %% Para def
    N=uav.param_GA.gene_length;
    % N=3;
    w_JA1=uav.w_JA1*uav.k_wJA1;
    w_JA2=uav.w_JA2*uav.k_wJA2;
    w_JB=uav.w_JB;
    w_JC=uav.w_JC*uav.k_wJC;

    % Adjust objective weights using fuzzy logic
    persistent fuzzy_adapter;
    if isempty(fuzzy_adapter)
        fuzzy_adapter=SearchPhaseWeightFIS();
    end
    % Compute the adjusted weights with the fuzzy inference system.
    adjusted_weights = fuzzy_adapter.adjust_weights(uav,UAV, i, time); 
    % adjusted_weights=0;
    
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
        'FunctionTolerance', 0.05);    
    
    % constraint penalty factor def
    penalty_factor = 1e2; 
    
    % 
    fitnessFunc = @(individual) constrained_fitness(individual, ...
        uav, N, w_JA1, w_JA2, w_JB, w_JC, state_limits, obs_pos, obs_r, penalty_factor,tar,adjusted_weights);

    %% PSO optimization
    [best_individual, ~] = particleswarm(fitnessFunc, 3*N, lb, ub, options);
    
    %% Result cal
    [position_series, yaw_series,~,xyz,v_series,pitch_series]=Generate_Route_continous(uav,best_individual,N);

    uav.vel_r=v_series(1);
    uav.theta_r=pitch_series(1);
    uav.zr=xyz(1,3);
    uav.best_individual_uav=best_individual;
    % xy_series=position_series(:,1:3);
    % detect_table=Detect_Cover_Grid(uav,xy_series,yaw_series);
    % detect_table=Detect_Cover_Grid_Modified(uav,position_series,yaw_series,pitch_series);
    % [JA1,JA2]=J_A(detect_table);
    % JB=J_B(best_individual);
    % JC=J_C(uav,xy_series);
    % 
    %  obj_data=[JA1,  JA1,    JA1,    w_JA1;...
    %           JA2,  JA2,    JA2,    w_JA2;...
    %           JB,   JB,     JB,     w_JB;...
    %           JC,   JC,     JC,     w_JC];
    obj_data=1;

    if uav.TAR_id~=0
        tar=tar(uav.TAR_id);
        J7 = sum((xyz(:,1)-tar.x).^2+(xyz(:,2)-tar.y).^2);
        JD= -8e-1*(sum((xyz(:,3)-150).^2));
        uav.co_wei_record(7,time.step)=J7;
        uav.co_wei_record(6,time.step)=-JD;
    else
        xy_series = position_series(:, 1:3);
        detect_table = Detect_Cover_Grid(uav, xy_series, yaw_series);
        % detect_table = Detect_Cover_Grid_Modified(uav, position_series, yaw_series,pitch_series);
        [JA1, JA2] = J_A(detect_table);  % To encourage exploration, the intended rule treats cells with probability above 0.8 as detected and excludes them from JA1.
        % JB = J_B(individual);
        JC = J_C(uav, xy_series);
        J5=J_5(uav,position_series);  % Encourage cooperation among UAVs within communication range.
        J6=J_6(uav,position_series);  % Reduce field-of-view overlap among UAVs within communication range.
        JD=-8e-1*(sum((xyz(:,3)-150).^2));
        
        uav.co_wei_record(1,time.step)=-adjusted_weights.w_JA1*JA1;
        uav.co_wei_record(2,time.step)=-adjusted_weights.w_JA2*JA2;
        uav.co_wei_record(3,time.step)=-adjusted_weights.w_JC*JC;
        uav.co_wei_record(4,time.step)=adjusted_weights.w_J5*J5;
        uav.co_wei_record(5,time.step)=adjusted_weights.w_J6*J6;
        uav.co_wei_record(6,time.step)=-adjusted_weights.w_JD*JD;
    end

end

%% Cost def
function fitness = constrained_fitness(individual, uav, N, ...
    w_JA1, w_JA2, w_JB, w_JC, state_limits, obs_pos, obs_r, penalty_factor,tar,adjusted_weights)
    
   
    results = evaluate_individual(individual, uav, N, ...
        w_JA1, w_JA2, w_JB, w_JC, state_limits, obs_pos, obs_r,tar,adjusted_weights);
    
    % constraint violation cal
    constraint_violation = sum(max(0, results.c));
    
    % cost cal
    fitness = results.cost + penalty_factor * constraint_violation;
end

%% 
function results = evaluate_individual(individual, uav, N, w_JA1, w_JA2, ~, ~, state_limits, obs_pos, obs_r,tar,adjusted_weights)
    [position_series, yaw_series, ~, xyz, v_series, pitch_series] = Generate_Route_continous(uav, individual, N);
    if uav.TAR_id~=0
        tar=tar(uav.TAR_id);
        J7 = sum((xyz(:,1)-tar.x).^2+(xyz(:,2)-tar.y).^2);
        JD= -8e-1*(sum((xyz(:,3)-150).^2));
        results.cost = -JD+J7;
    else
        xy_series = position_series(:, 1:3);
        detect_table = Detect_Cover_Grid(uav, xy_series, yaw_series);
        % detect_table = Detect_Cover_Grid_Modified(uav, position_series, yaw_series,pitch_series);
        [JA1, JA2] = J_A(detect_table);  % To encourage exploration, the intended rule treats cells with probability above 0.8 as detected and excludes them from JA1.
        % JB = J_B(individual);
        JC = J_C(uav, xy_series);
        J5=J_5(uav,position_series);  % Encourage cooperation among UAVs within communication range.
        J6=J_6(uav,position_series);  % Reduce field-of-view overlap among UAVs within communication range.
        JD=-8e-1*(sum((xyz(:,3)-150).^2));
    
        obj_value = adjusted_weights.w_JA1*JA1 + adjusted_weights.w_JA2*JA2 + adjusted_weights.w_JC*JC-adjusted_weights.w_J5*J5-adjusted_weights.w_J6*J6+adjusted_weights.w_JD*JD;
        results.cost = -obj_value;
    end

    % constraint cal
    [results.c, results.ceq] = vectorized_constraints(N, xyz, v_series, pitch_series, yaw_series, state_limits, obs_pos, obs_r, uav);
end

%% Constraint function def
function [c, ceq] = vectorized_constraints(~, xyz, v_series, pitch_series, yaw_series, limits, obs_pos, obs_r, ~)
    % state_constraint cal
    c = 100*[
        max(v_series - limits.v_lim(2), 0)/(limits.v_lim(2)-10);
        max(10 - v_series, 0)/(limits.v_lim(2)-10);
        max(pitch_series - limits.theta_lim(2), 0)/(limits.theta_lim(2)-limits.theta_lim(1));
        max(limits.theta_lim(1) - pitch_series, 0)/(limits.theta_lim(2)-limits.theta_lim(1));
        max(yaw_series - limits.yaw_lim(2), 0)/(limits.yaw_lim(2)-limits.yaw_lim(1));
        max(limits.yaw_lim(1) - yaw_series, 0)/(limits.yaw_lim(2)-limits.yaw_lim(1))
    ];
    
    margin = 100;              
    penalty_strength = 5e3;  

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
    
    out_of_bounds_indices = (min_d <= 0);
    if any(out_of_bounds_indices)
        boundary_penalties(out_of_bounds_indices) = abs(min_d(out_of_bounds_indices)).*1e9;
    end

    c = [c; boundary_penalties];
 
   

    % OBS avoidance cal
    if ~isempty(obs_pos)
        d_obs = pdist2(xyz(:,1:2), obs_pos);  
        c_obs = max(obs_r' - d_obs, [], 2);   
        c = [c; c_obs(:)];
    end
    
    ceq = [];
end

