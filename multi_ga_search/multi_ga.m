%**********************************************************************************************************************************
% Discription:multi uav for cooperative search with continuous control input &constraints
% Author: laotoudadianhua22
%**********************************************************************************************************************************
%% add path
addpath constraint_part
addpath cost_part
addpath dynamics
addpath init_part
addpath others
%% init
% MPC/simulation para def
clear;
clc;
N = 10;                                % predictive horizon
ts = 0.5;                              % sample time
t_sim = 120;                           % total simulation time
steps = t_sim / ts;

% init
[GS, map, OBS, property, TAR, time, UAV_Control, UAV_Coordinate] = init();
TAR_not_founded = TAR;                 

%% constraint def
% state constraints 
[x_max, x_min, y_max, y_min, z_max, z_min, v_max, v_min, theta_max, theta_min, ...
 psi_max, psi_min] = state_constraint(map, property); 
% control constraints
[a_max, a_min, q_max, q_min, r_max, r_min] = control_constraint(property); 

% state init for 4 UAVs
% state:[x,y,z,v,theta,psi]
x10 = [UAV_Coordinate(1).x; UAV_Coordinate(1).y; 0; UAV_Coordinate(1).vel; 0; UAV_Coordinate(1).yaw]; 
x20 = [UAV_Coordinate(2).x; UAV_Coordinate(2).y; 0; UAV_Coordinate(2).vel; 0; UAV_Coordinate(2).yaw];
x30 = [UAV_Coordinate(3).x; UAV_Coordinate(3).y; 0; UAV_Coordinate(3).vel; 0; UAV_Coordinate(3).yaw];
x40 = [UAV_Coordinate(4).x; UAV_Coordinate(4).y; 0; UAV_Coordinate(4).vel; 0; UAV_Coordinate(4).yaw];

% history para def
num_UAVs = 4;
state_dim = size(x10, 1);
control_dim = 3; % [a, q, r]

X_history = cell(num_UAVs, 1);
U_history = cell(num_UAVs, 1);

X_history{1} = zeros(state_dim, steps + 1); X_history{1}(:, 1) = x10;
X_history{2} = zeros(state_dim, steps + 1); X_history{2}(:, 1) = x20;
X_history{3} = zeros(state_dim, steps + 1); X_history{3}(:, 1) = x30;
X_history{4} = zeros(state_dim, steps + 1); X_history{4}(:, 1) = x40;

U_history{1} = zeros(control_dim, steps);
U_history{2} = zeros(control_dim, steps);
U_history{3} = zeros(control_dim, steps);
U_history{4} = zeros(control_dim, steps);

%% GA para def 
lb = repmat([a_min, q_min, r_min], 1, N);
ub = repmat([a_max, q_max, r_max], 1, N);
options = optimoptions('ga', ...
    'Display', 'off', ...
    'PopulationSize', 10, ... 
    'MaxGenerations', 10, ... 
    'UseParallel', false);   

%% main loop
fprintf('Starting simulation for %d UAVs...\n', num_UAVs);
tic; 

for k = 1:steps
    if isempty(TAR_not_founded)
        fprintf('All targets found at step %d. Simulation ending early.\n', k-1);
        steps = k-1; 
        break;
    end

    % --- Get Current States ---
    current_x = cell(num_UAVs, 1);
    for i = 1:num_UAVs
        current_x{i} = X_history{i}(:, k);
    end

    % --- Target Finding ---
    targets_found_this_step = false;
    indices_to_remove = [];
    for i = 1:num_UAVs
        current_xi = current_x{i};
        current_xg = floor(current_xi(1) / map.grid_size) + 1;
        current_yg = floor(current_xi(2) / map.grid_size) + 1;

        if ~isempty(TAR_not_founded)
            dist_to_targets = sqrt(([TAR_not_founded.xg] - current_xg).^2 + ([TAR_not_founded.yg] - current_yg).^2);
            [min_dist, nearest_target_idx_in_list] = min(dist_to_targets);
            found_distance_threshold = TAR(1).found_dis;

            if min_dist < found_distance_threshold
                original_target_index = find(arrayfun(@(t) isequal(t, TAR_not_founded(nearest_target_idx_in_list)), TAR)); 
                fprintf('UAV %d found Target %d (Original Index: %d) at step %d\n', i, nearest_target_idx_in_list, original_target_index, k);

                if ~ismember(nearest_target_idx_in_list, indices_to_remove)
                     indices_to_remove = [indices_to_remove, nearest_target_idx_in_list];
                     targets_found_this_step = true;
                end
                % UAV_Coordinate(i).found_tar_num = original_target_index; % Interface example
            end
        end
    end

    % update unfounded target
    if ~isempty(indices_to_remove)
        indices_to_remove = sort(indices_to_remove, 'descend');
        for idx = indices_to_remove
            TAR_not_founded(idx) = [];
        end
    end

    % --- Update Map Probability ---
    if targets_found_this_step || k == 1 
         map = map_prob_init(map, TAR_not_founded); 
    end


    % --- Optimization and Control Calculation for Each UAV ---
    U_opt = cell(num_UAVs, 1);
    u_current = cell(num_UAVs, 1);
    solve_times = zeros(num_UAVs, 1);

    % Decide whether to run GA sequentially or in parallel
    if options.UseParallel
        parfor i = 1:num_UAVs
           
            objective_i = @(U) cost(U, current_x{i}, N, ts, UAV_Coordinate(i), OBS, X_history{i}(:, 1:k), map); % Pass UAV_Coordinate(i) and specific history
            nonlcon_i = @(U) constraint(U, current_x{i}, N, ts, ...
                x_min, x_max, y_min, y_max, z_min, z_max, ...
                v_min, v_max, theta_min, theta_max, psi_min, psi_max);

            % Solve GA for UAV i
            t_start_ga = tic;
            [U_opt_i, ~] = ga(objective_i, control_dim * N, [], [], [], [], lb, ub, nonlcon_i, options);
            solve_times(i) = toc(t_start_ga);

            % Select and store control for UAV i
            u_current{i} = U_opt_i(1:control_dim)'; % Ensure it's a column vector
            U_opt{i} = U_opt_i; % Store full sequence if needed later
        end
    else % Sequential execution
        for i = 1:num_UAVs
            % Define objective and constraints for UAV i
            objective_i = @(U) cost(U, current_x{i}, N, ts, UAV_Coordinate(i), OBS, X_history{i}(:, 1:k), map);
            nonlcon_i = @(U) constraint(U, current_x{i}, N, ts, ...
                x_min, x_max, y_min, y_max, z_min, z_max, ...
                v_min, v_max, theta_min, theta_max, psi_min, psi_max);

            % Solve GA for UAV i
            t_start_ga = tic;
            [U_opt_i, ~] = ga(objective_i, control_dim * N, [], [], [], [], lb, ub, nonlcon_i, options);
            solve_times(i) = toc(t_start_ga);

             % Select and store control for UAV i
            u_current{i} = U_opt_i(1:control_dim)'; 
            U_opt{i} = U_opt_i;
        end
    end

    % --- Store Control Inputs ---
    for i = 1:num_UAVs
        if ~isempty(u_current{i})
             U_history{i}(:, k) = u_current{i};
        else
             warning('GA failed to find a solution for UAV %d at step %d. Applying zero control.', i, k);
             U_history{i}(:, k) = zeros(control_dim, 1);
             u_current{i} = zeros(control_dim, 1);
        end
    end

    % --- State Update for All UAVs ---
    for i = 1:num_UAVs
        dx = systemDynamics(current_x{i}, u_current{i});
        X_history{i}(:, k + 1) = current_x{i} + dx * ts;
    end

    if mod(k, 10) == 0
        fprintf('Current step: %d / %d (%.1f%%)\n', k, steps, 100 * k / steps);
    end
end

total_sim_time = toc;
fprintf('Simulation finished in %.2f seconds.\n', total_sim_time);
if isempty(TAR_not_founded)
    fprintf('All targets were successfully found.\n');
else
    fprintf('%d targets remain unfound.\n', numel(TAR_not_founded));
end

%% visulize
multi_visualize(map,X_history,U_history,OBS,TAR,k,ts);

