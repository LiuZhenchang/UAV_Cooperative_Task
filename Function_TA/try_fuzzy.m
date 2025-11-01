%% 示例使用
% 初始化控制器
mpc_controller = MPCController();

% 模拟无人机状态
current_state = [0, 0, 10, 0, 0, 0]; % [x, y, z, vx, vy, vz]
target_info = struct('position', [500, 50, 15]);
uav_states = [10, 5, 12, 0, 0, 0;  % 其他无人机
              -5, 8, 11, 0, 0, 0];
obstacle_info = struct('position', [25, 30, 12], 'radius', 5); % 障碍物

% 求解控制量
control = mpc_controller.solve_mpc(current_state, target_info, uav_states, obstacle_info);
disp('计算的控制量:');
disp(control);

% 可视化模糊系统
mpc_controller.fuzzy_adapter.plot_fis();