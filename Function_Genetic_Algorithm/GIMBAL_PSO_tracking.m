function  [best_individual,uav]=GIMBAL_PSO_tracking(time,UAV,i,TAR,property)
    %% Para def
    uav=UAV(i);
    tar=TAR(uav.TAR_id);
    % fprintf('start solving gimbal pso...\n');
    N=5;  %uav.param_GA.gene_length;
    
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
        'FunctionTolerance', 0.001);  
     % constraint penalty factor def
    penalty_factor = 1e2; 
    
    %% Optimization solve
    fitnessFunc = @(individual) constrainted_fitness(individual, uav, N,tar,state_limits, penalty_factor,UAV);
    [best_individual, ~] = particleswarm(fitnessFunc, 3*N, lb, ub, options);
   
    %% next gimbal state cal
    gimbal_series=Generate_Route_gimbal(uav,best_individual,N);
    uav.phi_g_r=gimbal_series(1,1);
    uav.theta_g_r=gimbal_series(1,2);
    uav.psi_g_r=gimbal_series(1,3);
    uav.predict_pos_gimbal=gimbal_series;

    [~,~,J_G2,J_G3,J_G4] = Cost_Gimbal(uav,gimbal_series,tar,UAV);
    uav.co_wei_record(12,time.step)=J_G2;
    uav.co_wei_record(13,time.step)=J_G3;
    uav.co_wei_record(14,time.step)=J_G4;
end
    

%% Cost def
function fitness = constrainted_fitness(individual,uav,N, tar, state_limits,penalty_factor,UAV)
    results = evaluate_individual(individual, uav, N, tar, state_limits,UAV);
    % constraint violation cal
    constraint_violation = sum(max(0, results.c));
    % cost cal
    fitness = results.cost + penalty_factor * constraint_violation;
end

%% Support function def
function results=evaluate_individual(individual, uav, N, tar, state_limits,UAV)
    gimbal_series = Generate_Route_gimbal(uav,individual,N);
    [obj_value,~,~,~,~] = Cost_Gimbal(uav,gimbal_series,tar,UAV);
    results.cost=obj_value;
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


