%% init
% MPC/simulation para def
clear;
clc;
N = 10;                                                                    % predictive horizon                                                    
ts = 0.25;                                                                 % sample time
t_sim =120;                                                                %simulation time
steps = t_sim / ts;     
% init
[GS,map,OBS,property,TAR,time,UAV_Control,UAV_Coordinate] = init();
TAR_not_founded=TAR;
% constraint def
% state
[x_max,x_min,y_max,y_min,z_max,z_min,v_max,v_min,theta_max,theta_min,...
    psi_max,psi_min] = state_constraint(map,property);
% control
[a_max,a_min,q_max,q_min,r_max,r_min] = control_constraint(property);
% state init
x0 = [UAV_Coordinate(1).x;UAV_Coordinate(1).y;0; UAV_Coordinate(1).vel;...
    0; UAV_Coordinate(1).yaw];                                             % state:[x,y,z,v,theta,psi]
%history para def
X_history=[];
X_history(:,1) = x0;
U_history = zeros(3, steps);   


%% GA para def
lb = repmat([a_min, q_min, r_min], 1, N); 
ub = repmat([a_max, q_max, r_max], 1, N);
options = optimoptions('ga',...
    'Display', 'off',...       
    'PopulationSize', 10,...   
    'MaxGenerations', 10,...    
    'UseParallel', false);      


%% main loop
minx=inf;
tic;
for k = 1:steps
    % current state
    current_x = X_history(:,k);
    %determin which tar is founded
    current_xg=floor(current_x(1)/map.grid_size)+1;
    current_yg=floor(current_x(2)/map.grid_size)+1;
    if min(sqrt(([TAR_not_founded.xg]-current_xg).^2 ...
            +([TAR_not_founded.yg]-current_yg).^2))<TAR(1).found_dis
        [~,founded_index]=min(sqrt(([TAR_not_founded.xg]-current_xg).^2 ...
            +([TAR_not_founded.yg]-current_yg).^2));
        fprintf('Target founded at %d steps\n', k);
        % UAV_coordinate(i).found_tar_num=found_index; %接口，用于确认当前无人机找到的目标序号，可用于后续跟踪
        TAR_not_founded(founded_index)=[];
    end
    %update map prob
    map=map_prob_init(map,TAR_not_founded);
    % opt problem def
    objective = @(U) cost(U, current_x, N, ts,UAV_Coordinate,OBS,X_history,map);
    nonlcon = @(U) constraint(U, current_x, N, ts,...
        x_min, x_max, y_min, y_max, z_min, z_max,...
        v_min, v_max, theta_min, theta_max, psi_min, psi_max);
    
    % solve
    t_start = tic;
    [U_opt,j] = ga(objective, 3*N, [], [], [], [], lb, ub, nonlcon, options);
    solve_time = toc(t_start);
    
    % control select
    u = U_opt(1:3);
    U_history(:,k) = u;
    
    % state update
    dx = systemDynamics(current_x, u);
    X_history=[X_history current_x + dx * ts];
    if mod(k,10)==0
        fprintf('Current step is: %d\n', k);
        fprintf('Current program progress is %.3f percent\n',100*k/steps)
    end
    if isempty(TAR_not_founded)
        break;
    end
end
disp('Done!')
toc;
%% visualize
visualize(ts,t_sim,X_history,U_history,OBS,TAR,map,k)




