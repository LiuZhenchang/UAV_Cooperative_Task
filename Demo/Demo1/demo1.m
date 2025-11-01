%**********************************************************************************************************************************
% Discription:simulation of 4 homogenous UAVs, using jumping grid method, with communication constraints and stationary obstacles
% Author: Zhengchang Liu
%**********************************************************************************************************************************

%% Initialize parameters
clear;
close all;
clc;
time_start=tic;
% Define map information
map.x_min = 0;                                              % Minimum value in the x-direction of the map (meters)
map.x_max = 1600;                                           % Maximum value in the x-direction of the map (meters)
map.y_min = 0;                                              % Minimum value in the y-direction of the map (meters)
map.y_max = 800;                                            % Maximum value in the y-direction of the map (meters)
map.grid_size = 5;                                          % Square grid edge length (meters)
map.z_min=0;
map.z_max=250;
% Define simulation time information
time.delta = 1;                                             % Simulation step size
time.step = 0;                                              % Simulation step number
time.step_max = 100;                                        % Simulation maximum step number
time.t = 0;                                                 % Simulation time t = delta*step

% Define simulation properties
property.sim.flag_plot = 1;                                 % Whether to draw search results during the simulation process
property.sim.plot_interval = 30;                            % Drawing interval

% Define UAV cluster properties
property.uav.num = 6;                                       % Number of drones
property.uav.initflag = 0;                                  % Initialization method, 0 manual, 1 automatic
property.uav.vel_lim = [0,20];                             % speed limit  旋翼[0,20],固定翼[15,50] m/s
property.uav.acc_lim = [-6,6];                              % acceleration rate limit
property.uav.yaw_lim = [-pi,pi];                            % Heading angle limiting
property.uav.yaw_rate_lim = [-pi/4,pi/4];                   % Heading angular velocity limit
property.uav.pitch_lim=deg2rad([-15,15]);
property.uav.pitch_rate_lim=[-pi/12,pi/12];
property.uav.PID_roll = [15,0,0];                           % PID parameters of Roll channel
property.uav.PID_pitch = [10,0,0];                          % PID parameters of pitch channel
property.uav.PID_yaw = [5,0,10];                            % PID parameters of yaw channel
property.uav.footprint_length = 100;                        % Path record length
property.uav.com_distance = 320;                            % Communication range
property.uav.com_type=0;                                    % Communication mode, 0 local, 1 global
property.uav.expert_system = 1;                             % Whether to use expert system, 0 no, 1 yes
property.uav.foresee_traj=0;                                % Whether foresee the path of other UAVs, 0 no, 1 yes
property.uav.foresee_num=3;                                 % Consider the pre planned steps of other UAVs when making decisions
property.uav.APF_distance = 10;                            % Effective range of artificial potential field
property.uav.APF_param1 = 0.6*10e-2;                        % Artificial potential field parameters miu
property.uav.APF_param2 = 10;                               % Artificial potential field parameters k
property.uav.d_tar = 160;                                   % Target warning distance
property.uav.d_obs = 30;                                    % Obstacle warning distance
property.uav.safe_xg = 2;                                   % The number of safe grids from the UAV to the x boundary of map
property.uav.safe_yg = 2;                                   % The number of safe grids from the UAV to the y boundary of map
property.uav.safe_obs = 20;                                 % Safe distance from the UAV to obstacles
property.uav.safe_uav = 30;                                 % Safe distance between UAVs
property.uav.seeker_type = 1;                               % Types of FOV
property.uav.seeker_pd = 0.80;                              % Target detection probability
property.uav.seeker_pf = 0.00;                              % Target false alarm probability
property.uav.search_interval = 1;                           % Search algorithm call interval
property.uav.search_jump = 1;                               % Jumping grid number, ultimately determined by the expert system
property.uav.search_count = ...
property.uav.search_interval/time.delta;
property.uav.phi_g_lim=deg2rad([-30,30]);  %云台滚转、俯仰、偏航
property.uav.theta_g_lim=deg2rad([-30,30]);
property.uav.psi_g_lim=deg2rad([-180,180]);
property.uav.p_g_lim=deg2rad([-10,10]);
property.uav.q_g_lim=deg2rad([-10,10]);
property.uav.r_g_lim=deg2rad([-10,10]);
% Define targets properties
property.tar.num = 3;                                       % target number
property.tar.initflag = 0;                                  % Initialization method, 0 manual, 1 automatic
property.tar.x_lim = [map.x_min,map.x_max];                % Target position limitation in x dirextion
property.tar.y_lim = [map.y_min,map.y_max];                 % Target position limitation in y dirextion
property.tar.vel_lim = [20,40];                             % Target velocity limitation
property.tar.acc_lim = [-2,2];                              % Target acceleration limitation
property.tar.yaw_lim = [-pi,pi];                            % Target yaw limitation
property.tar.yaw_rate_lim = [-pi/7,pi/7];                   % Target rate limitation
property.tar.footprint_length = 400;                        % Target path record length

% Define obstacles properties
property.obs.num = 6;                                       % Obstacle number
property.obs.initflag = 0;                                  % Initialization method, 0 manual, 1 automatic
property.obs.x_lim = [map.x_min,map.x_max];                 % Obstacle position limitation in x dirextion
property.obs.y_lim = [map.y_min,map.y_max];                 % Obstacle position limitation in y dirextion
property.obs.r_lim = [20,80];                               % Obstacle radius limitation

% Define genetic algorithm parameters
property.GA.population_num = 100;                           % population number
property.GA.gene_length = 5;                                % Gene length，ultimately determined by the expert system
property.GA.mp = 0.5;                                       % mutation probability
property.GA.cp = 0.5;                                       % cross probability
property.GA.iteration = 50;                                 % maximum generation number

% Initialize object information
UAV_Coordinate = ...                                        % Initialize the UAVs structure array in companion computer
    Creat_UAV_Coordinate(property,map);
UAV_Control = ...                                           % Initialize the UAVs structure array in controller
    Creat_UAV_Control(property.uav,UAV_Coordinate,map);
TAR = Creat_TAR(property.tar,map);                          % Initialize the targets structure array
OBS = Creat_OBS(property.obs);                              % Initialize the obstacles structure array
GS = Creat_Ground_Station(time,property,map,TAR);           % Initialize the ground station
UAV_Coordinate = ...                                        % Initialize the search information
    Init_UAV_Map(UAV_Coordinate,GS);
for i=1:property.uav.num
    kalman_filter(i)=Creat_Kalman();
    kalman_filter2(i)=Creat_Kalman();
    kalman_filter3(i)=Creat_Kalman();
    kalman_filter4(i)=Creat_Kalman();
    kalman_filter5(i)=Creat_Kalman();
end
output_folder = 'simulation_figures'; 

% 检查文件夹是否存在，如果不存在，则创建它
% if ~isfolder(output_folder)
%     mkdir(output_folder);
%     fprintf('成功创建文件夹: %s\n', output_folder);
% end 
%% Search loop
print_count=0;
plot_count=0;
fprintf('Start searching...\n');
for step=1:time.step_max
    time.step=step;
    print_count=print_count+1;
    if print_count==10
        fprintf('Step number = %d, finised %d percent\n',...
            step,step/time.step_max*100);
        print_count=0;
    end
    % Determine whether to draw simulation results
    if property.sim.flag_plot
        plot_count=plot_count+1;
        if plot_count==property.sim.plot_interval
            if(step>property.sim.plot_interval)
                close(F);
            end
            F = Plot_UAV_Trajectory(map,GS,UAV_Coordinate,TAR,OBS);
            drawnow;
            % base_filename = sprintf('trajectory_step_%d.fig', step);
            % full_path_to_save = fullfile(output_folder, base_filename);
            % savefig(F, full_path_to_save);
            plot_count=0;
        end
    end

    % Perform distributed computing with each UAV as a separate entity
    for i=1:property.uav.num
        UAV_Coordinate(i)=...                               % Companion computer get data from the controller
            Trans_Mesg(UAV_Coordinate(i),UAV_Control(i),0);
        for j=1:property.tar.num  %进行一个简单的任务分配
            if UAV_Coordinate(i).target_info(j,1)~=0 && UAV_Coordinate(i).target_info(j,4)==0
                % for trakc_k=1:4
                %     UAV_Coordinate(trakc_k).target_info(j,4)=1;
                %     UAV_Coordinate(trakc_k).TAR_id=j;
                % end
                
                %在任务分配中是全局通信，因为通信范围内无人机不足
                UAV_Coordinate = TaskAllocation(UAV_Coordinate,TAR,j,OBS);
            end
        end
        if UAV_Coordinate(i).TAR_id~=0 && norm([UAV_Coordinate(i).x-TAR(UAV_Coordinate(i).TAR_id).x,UAV_Coordinate(i).y-TAR(UAV_Coordinate(i).TAR_id).y])<200  %根据任务分配结果决定执行跟踪还是搜索
            % 预测目标位置  
            if isnan(kalman_filter(i).x(1)) && isnan(kalman_filter(i).x(2))
                kalman_filter(i).x= [TAR(UAV_Coordinate(i).TAR_id).x; TAR(UAV_Coordinate(i).TAR_id).y; 0; 0];
                kalman_filter2(i).x= [TAR(UAV_Coordinate(i).TAR_id).x; TAR(UAV_Coordinate(i).TAR_id).y; 0; 0];
                kalman_filter3(i).x= [TAR(UAV_Coordinate(i).TAR_id).x; TAR(UAV_Coordinate(i).TAR_id).y; 0; 0];
                kalman_filter4(i).x= [TAR(UAV_Coordinate(i).TAR_id).x; TAR(UAV_Coordinate(i).TAR_id).y; 0; 0];
                kalman_filter5(i).x= [TAR(UAV_Coordinate(i).TAR_id).x; TAR(UAV_Coordinate(i).TAR_id).y; 0; 0];
            end
            kalman_filter(i)=kalman_tar_pos(kalman_filter(i),[TAR(UAV_Coordinate(i).TAR_id).x; TAR(UAV_Coordinate(i).TAR_id).y]);
            kalman_filter2(i)=kalman_tar_pos(kalman_filter2(i),[kalman_filter(i).x(1); kalman_filter(i).x(2)]);
            kalman_filter3(i)=kalman_tar_pos(kalman_filter3(i),[kalman_filter2(i).x(1); kalman_filter2(i).x(2)]);
            kalman_filter4(i)=kalman_tar_pos(kalman_filter4(i),[kalman_filter3(i).x(1); kalman_filter3(i).x(2)]);
            kalman_filter5(i)=kalman_tar_pos(kalman_filter5(i),[kalman_filter4(i).x(1); kalman_filter4(i).x(2)]);
            
            % if i==1  %记录预测轨迹
            %     record_kalman_tar_pos(:,step)=kalman_filter(i).x;
            %     record_kalman_tar_pos2(:,step)=kalman_filter2(i).x;
            %     record_kalman_tar_pos3(:,step)=kalman_filter3(i).x;
            % end
            
            %预测位置坐标转网格坐标
            kalman_filter_xg=ceil(kalman_filter(i).x(1)/map.grid_size);
            kalman_filter_yg=ceil(kalman_filter(i).x(2)/map.grid_size);
            TAR(UAV_Coordinate(i).TAR_id).xpred=[kalman_filter(i).x(1),kalman_filter2(i).x(1),kalman_filter3(i).x(1),kalman_filter4(i).x(1),kalman_filter5(i).x(1)];
            TAR(UAV_Coordinate(i).TAR_id).ypred=[kalman_filter(i).x(2),kalman_filter2(i).x(2),kalman_filter3(i).x(2),kalman_filter4(i).x(2),kalman_filter5(i).x(2)];

            %根据预测位置更新目标概率地图
            UAV_Coordinate(i).proba(kalman_filter_xg,kalman_filter_yg)=1;

            % 更新两张地图
            UAV_Coordinate(i) = Track_Grid(UAV_Coordinate(i),TAR);

            % 信息融合 融合邻机地图
            UAV_Coordinate(i)=Com_UAV_track(i,UAV_Coordinate(i),UAV_Coordinate);
            
            [~,UAV_Coordinate(i)]=UAV_PSO_tracking(UAV_Coordinate,i,TAR,property,map,OBS,time);
            UAV_Coordinate(i) = Update_Track_Self(UAV_Coordinate(i),time);  %自身路径信息更新
            [~,UAV_Coordinate(i)]=GIMBAL_PSO_tracking(UAV_Coordinate,i,TAR,property);

            [~,~,shifta,shiftb,A,B,C]=ellipse_cal(UAV_Coordinate(i));
            ellipse_center_x_world = UAV_Coordinate(i).x + shifta; 
            ellipse_center_y_world = UAV_Coordinate(i).y + shiftb;
            rel_x = TAR(UAV_Coordinate(i).TAR_id).x - ellipse_center_x_world;
            rel_y = TAR(UAV_Coordinate(i).TAR_id).y - ellipse_center_y_world;
            UAV_Coordinate(i).ellipse_value = A * rel_x^2 + B * rel_x * rel_y + C * rel_y^2;
            % 先不考虑跟丢
            % if UAV_Coordinate(i).ellipse_value>10  %当目标出视场退出跟踪，并给目标最后出现的点一个高存在概率
            %     xg_miss_target=TAR(UAV_Coordinate(i).TAR_id).xg;
            %     yg_miss_target=TAR(UAV_Coordinate(i).TAR_id).yg;
            %     UAV_Coordinate(i).proba(xg_miss_target,yg_miss_target)=0.7;
            %     for target_index=1:4
            %         UAV_Coordinate(i).target_info(UAV_Coordinate(i).TAR_id,target_index)=0;
            %     end
            %     UAV_Coordinate(i).TAR_id=0;
            %     kalman_filter(i).x= [NaN; NaN; 0; 0];
            % end

        else
            UAV_Coordinate(i)=...                               % Companion computer starts computing
                UAV_Companion_Computer...
                (time,i,UAV_Coordinate,TAR,OBS,property,map);
        end
        UAV_Control(i)=...                                  % Controller get data from the companion computer
            Trans_Mesg(UAV_Coordinate(i),UAV_Control(i),1);
        UAV_Control(i)=...                                  % Controller starts computing
            UAV_Flight_Controller(UAV_Control(i));
        uav_state=[UAV_Coordinate(i).x UAV_Coordinate(i).y UAV_Coordinate(i).z UAV_Coordinate(i).theta UAV_Coordinate(i).yaw...
                   UAV_Coordinate(i).phi_g UAV_Coordinate(i).theta_g UAV_Coordinate(i).psi_g UAV_Coordinate(i).TAR_id];
        UAV_Coordinate(i).search_state_history=[UAV_Coordinate(i).search_state_history;uav_state];
        [ai,bi,shifta,shiftb,A,B,C]=ellipse_cal(UAV_Coordinate(i));
        UAV_Coordinate(i).search_ellipse_history=[UAV_Coordinate(i).search_ellipse_history;[ai,bi,shifta,shiftb,A,B,C]];
    end
    OBS=OBS_Movement(OBS,time,map);                         % Update obstacles position
    TAR=TAR_Movement(TAR,time,map,OBS);  %在搜索中增加目标移动
    GS=Com_Station(time,UAV_Coordinate,GS);                 % Update ground station information
    for j =1:length(TAR)
        TAR(j).history_search=[TAR(j).history_search;[TAR(j).x TAR(j).y]];
    end
end

fprintf('Done!');


%% Task Allocation
% distance_matrix=GetDistance(UAV_Coordinate,TAR);
% ta=TaskAllocation(distance_matrix,1e5,'min');
% ta_sorted=sortrows(ta);
% fprintf('Allocation result:\n');
% for i=1:length(UAV_Coordinate)
%     UAV_Coordinate(ta(i,1)).TAR_id=TAR(ta(i,2)).id;
%     fprintf('UAV num:%d,TAR num:%d\n',i,ta_sorted(i,2));
% end

%% Tracking loop
% fprintf('Start tracking...\n');
% tracking_step=150;
% for time_step=1:1*tracking_step
%     time.step=time_step;
%     if mod(time_step,10)==0
%         fprintf('Step number = %d, finised %d percent\n',...
%             time_step,time_step/(tracking_step)*100);
%     end
%     for i =1:property.uav.num
%         UAV_Coordinate(i)=...                               % Companion computer get data from the controller
%             Trans_Mesg(UAV_Coordinate(i),UAV_Control(i),0);
%         [~,UAV_Coordinate(i)]=UAV_PSO_tracking(UAV_Coordinate,i,TAR,property,map,OBS,time);
%         [~,UAV_Coordinate(i)]=GIMBAL_PSO_tracking(UAV_Coordinate,i,TAR,property);
%         UAV_Control(i)=...                                  % Controller get data from the companion computer
%             Trans_Mesg(UAV_Coordinate(i),UAV_Control(i),1);
%         UAV_Control(i)=...                                  % Controller starts computing
%             UAV_Flight_Controller(UAV_Control(i));
%         uav_state=[UAV_Coordinate(i).x UAV_Coordinate(i).y UAV_Coordinate(i).z UAV_Coordinate(i).theta UAV_Coordinate(i).yaw...
%                    UAV_Coordinate(i).phi_g UAV_Coordinate(i).theta_g UAV_Coordinate(i).psi_g];
%         UAV_Coordinate(i).state_history=[UAV_Coordinate(i).state_history;uav_state];
%         [ai,bi,shifta,shiftb,A,B,C]=ellipse_cal(UAV_Coordinate(i));
%         UAV_Coordinate(i).ellipse_history=[UAV_Coordinate(i).ellipse_history;[ai,bi,shifta,shiftb,A,B,C]];
%     end
%     for j =1:length(TAR)
%         TAR(j).history_position=[TAR(j).history_position;[TAR(j).x TAR(j).y]];
%     end
%     OBS=OBS_Movement(OBS,time,map);                         % Update obstacles position
%     TAR=TAR_Movement(TAR,time,map);
%     GS=Com_Station(time,UAV_Coordinate,GS);                 % Update ground station information
% end
toc(time_start);
% Plot_UAV_Trajectory_Tracking(map,UAV_Coordinate,OBS,TAR);
% Plot_UAV_Trajectory_Dynamic(map,GS,UAV_Coordinate,TAR,OBS);
Plot_UAV_Animation(map, GS, UAV_Coordinate, TAR, OBS);

