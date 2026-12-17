function  [uav,best_individual]=RH_PSO_GIMBAL(uav,property,next_state)
    %% Para def
    % fprintf('start solving gimbal pso...\n');
    N=uav.param_GA.gene_length;
    w_JA1=uav.w_JA1*uav.k_wJA1;
    w_JA2=uav.w_JA2*uav.k_wJA2;
    
    % control constraint def
    pg_min=property.uav.p_g_lim(1);pg_max=property.uav.p_g_lim(2);
    qg_min=property.uav.q_g_lim(1);qg_max=property.uav.q_g_lim(2);
    rg_min=property.uav.r_g_lim(1);rg_max=property.uav.r_g_lim(2);

    % state constraint def
    state_limits.phi_lim=property.uav.phi_g_lim;
    state_limits.theta_lim=property.uav.theta_g_lim;
    state_limits.psi_lim=property.uav.psi_g_lim;
    
    %% PSO Problem def
    lb = repmat([pg_min, qg_min, rg_min], 1, N);
    ub = repmat([pg_max, qg_max, rg_max], 1, N);

    %options def
    options = optimoptions('particleswarm', ...
        'Display', 'off', ...          
        'SwarmSize', 5, ...            
        'MaxIterations',50, ...         
        'UseParallel', false, ...        
        'InertiaRange', [0.5 1.5], ...  
        'SelfAdjustmentWeight', 1, ... 
        'SocialAdjustmentWeight', 3, ... 
        'FunctionTolerance', 0.1);  
     % constraint penalty factor def
    penalty_factor = 1e5; 
    
    %% Optimization solve
    fitnessFunc = @(individual) constrainted_fitness(individual, ...
        uav, N, w_JA1, w_JA2,state_limits, penalty_factor,next_state);
    [best_individual, ~] = particleswarm(fitnessFunc, 3*N, lb, ub, options);
   
    %% next gimbal state cal
    gimbal_series=Generate_Route_gimbal(uav,best_individual,1);
    uav.phi_g_r=gimbal_series(1);
    uav.theta_g_r=gimbal_series(2);
    uav.psi_g_r=gimbal_series(3);
end
    

%% Cost def
function fitness = constrainted_fitness(individual,uav,N,w_JA1,w_JA2,state_limits,penalty_factor,next_state)
    results = evaluate_individual(individual, uav, N, w_JA1, w_JA2, state_limits,next_state);
    % constraint violation cal
    constraint_violation = sum(max(0, results.c));
    % cost cal
    fitness = results.cost + penalty_factor * constraint_violation;
end

%% Support function def
function results=evaluate_individual(individual, uav, N, w_JA1, w_JA2, state_limits,next_state)
    gimbal_series = Generate_Route_gimbal(uav,individual,N);
    %% Evaluate coverage using Detect_Cover_Grid_gimbal
    detect_table_gimbal = Detect_Cover_Grid_gimbal(uav,gimbal_series,next_state); %such as
    [JA1, JA2] = J_A(detect_table_gimbal);
    obj_value = 2*w_JA1*JA1 + 1.2*w_JA2*JA2;
    results.cost=-obj_value;
    %constraint cal
    [results.c,results.ceq]=constraint_cal(gimbal_series,state_limits);
end

function [c,ceq]=constraint_cal(gimbal_series,limits)
    c=100*[
      max(gimbal_series(:,1)-limits.phi_lim(2),0)/(limits.phi_lim(2)-limits.phi_lim(1));
      max(limits.phi_lim(1)-gimbal_series(:,1),0)/(limits.phi_lim(2)-limits.phi_lim(1));
      max(gimbal_series(:,2)-limits.theta_lim(2),0)/(limits.theta_lim(2)-limits.theta_lim(1));
      max(limits.theta_lim(1)-gimbal_series(:,2),0)/(limits.theta_lim(2)-limits.theta_lim(1));
      max(gimbal_series(:,3)-limits.psi_lim(2),0)/(limits.psi_lim(2)-limits.psi_lim(1));
      max(limits.psi_lim(1)-gimbal_series(:,3),0)/(limits.psi_lim(2)-limits.psi_lim(1));];
     
    ceq=[];
end


