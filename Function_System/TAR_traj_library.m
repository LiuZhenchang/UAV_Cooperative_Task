% 带边界约束和障碍物避让的随机目标轨迹生成程序
clc;
clear;
close all;

%% 参数设置
Ts = 1; % 采样时间（秒）
t_total = 100; % 总模拟时间（秒）
t = 0:Ts:t_total;
n_steps = length(t);

% 随机运动参数
max_acceleration = 2; % 最大加速度 (m/s²)
min_speed = 1;        % 最小速度 (m/s)
max_speed = 10;        % 最大速度 (m/s)
direction_change_prob = 0.05; % 方向改变概率

% 边界约束
x_min_bound = 0; x_max_bound = 1600; % X轴边界
y_min_bound = 0; y_max_bound = 800;  % Y轴边界

% 设置随机种子以便重现结果
rng(randi(100)); % 可以更改这个数字获得不同的随机轨迹

%% 定义障碍物
% 障碍物格式: [中心x, 中心y, 半径]
obstacles = [
    400, 300, 100;   % 障碍物1
    800, 200, 80;    % 障碍物2
    1200, 500, 120;  % 障碍物3
    600, 600, 90;    % 障碍物4
    1000, 700, 110   % 障碍物5
];

%% 初始化目标状态
target_pos = zeros(2, n_steps);
target_vel = zeros(2, n_steps);

% 初始位置（在边界内）
target_pos(:, 1) = [100; 100]; % 起始点（避开边界）

% 初始速度方向
current_vel = [min_speed; 0];
current_acc = [0; 0];

%% 生成随机轨迹（带边界约束和障碍物避让）
collision_count = 0; % 碰撞计数器

for k = 2:n_steps
    % 以一定概率改变运动方向
    if rand() < direction_change_prob
        % 随机新方向
        new_angle = 2*pi*rand();
        new_speed = min_speed + (max_speed - min_speed)*rand();
        current_vel = new_speed * [cos(new_angle); sin(new_angle)];
    end
    
    % 随机加速度变化
    acc_magnitude = max_acceleration * (2*rand()-1);
    acc_angle = 2*pi*rand();
    current_acc = acc_magnitude * [cos(acc_angle); sin(acc_angle)];
    
    % 限制加速度大小
    if norm(current_acc) > max_acceleration
        current_acc = current_acc / norm(current_acc) * max_acceleration;
    end
    
    % 更新速度
    current_vel = current_vel + current_acc * Ts;
    
    % 限制速度范围
    speed = norm(current_vel);
    if speed > max_speed
        current_vel = current_vel / speed * max_speed;
    elseif speed < min_speed
        current_vel = current_vel / speed * min_speed;
    end
    
    % 预测新位置
    new_pos = target_pos(:, k-1) + current_vel * Ts;
    
    % 边界约束处理
    new_pos(1) = min(max(new_pos(1), x_min_bound), x_max_bound);
    new_pos(2) = min(max(new_pos(2), y_min_bound), y_max_bound);
    
    % 障碍物避让处理
    avoid_direction = [0; 0];
    for i = 1:size(obstacles, 1)
        obs_center = obstacles(i, 1:2)';
        obs_radius = obstacles(i, 3);
        
        % 计算到障碍物的距离
        dist_to_obs = norm(new_pos - obs_center);
        
        % 如果距离小于安全距离（障碍物半径+缓冲距离）
        if dist_to_obs < obs_radius + 10 % 10米缓冲距离
            collision_count = collision_count + 1;
            
            % 计算避让方向（远离障碍物中心）
            avoid_dir = (new_pos - obs_center) / dist_to_obs;
            
            % 计算避让强度（距离越近，避让越强）
            avoid_strength = min(1, (obs_radius + 10 - dist_to_obs) / 10);
            
            % 累加避让方向
            avoid_direction = avoid_direction + avoid_strength * avoid_dir;
        end
    end
    
    % 如果有避让方向，调整速度和位置
    if norm(avoid_direction) > 0
        % 归一化避让方向
        avoid_direction = avoid_direction / norm(avoid_direction);
        
        % 调整速度方向（混合原方向和避让方向）
        current_vel = 0.7 * current_vel + 0.3 * norm(current_vel) * avoid_direction;
        
        % 重新计算位置（沿新方向）
        new_pos = target_pos(:, k-1) + current_vel * Ts;
        
        % 再次应用边界约束
        new_pos(1) = min(max(new_pos(1), x_min_bound), x_max_bound);
        new_pos(2) = min(max(new_pos(2), y_min_bound), y_max_bound);
    end
    
    % 更新位置
    target_pos(:, k) = new_pos;
    
    % 记录速度
    target_vel(:, k) = current_vel;
end

%% 轨迹可视化
figure('Position', [100, 100, 1200, 800]);

% 1. 轨迹图
subplot(2, 2, [1, 2]);
hold on;

% 绘制边界
rectangle('Position', [x_min_bound, y_min_bound, x_max_bound-x_min_bound, y_max_bound-y_min_bound], ...
          'EdgeColor', 'k', 'LineWidth', 1.5, 'LineStyle', '--');

% 绘制障碍物
for i = 1:size(obstacles, 1)
    viscircles(obstacles(i, 1:2), obstacles(i, 3), 'Color', 'r', 'LineWidth', 1.5);
    text(obstacles(i, 1), obstacles(i, 2), sprintf('障碍物%d', i), ...
        'HorizontalAlignment', 'center', 'FontSize', 10, 'Color', 'r');
end

% 绘制轨迹
plot(target_pos(1, :), target_pos(2, :), 'b-', 'LineWidth', 2);
scatter(target_pos(1, 1), target_pos(2, 1), 100, 'g', 'filled', 'MarkerEdgeColor', 'k');
scatter(target_pos(1, end), target_pos(2, end), 100, 'r', 'filled', 'MarkerEdgeColor', 'k');

% 添加几个时刻的位置标记
marker_steps = round(linspace(1, n_steps, 10));
for i = 1:length(marker_steps)
    step = marker_steps(i);
    plot(target_pos(1, step), target_pos(2, step), 'ro', 'MarkerSize', 10, 'LineWidth', 2);
    text(target_pos(1, step)+0.3, target_pos(2, step)+0.3, sprintf('t=%.1fs', t(step)), 'FontSize', 10);
end

% 添加速度向量
quiver_steps = round(linspace(1, n_steps, 15));
for i = 1:length(quiver_steps)
    step = quiver_steps(i);
    quiver(target_pos(1, step), target_pos(2, step), ...
           target_vel(1, step), target_vel(2, step), ...
           0.5, 'r', 'LineWidth', 1.5, 'MaxHeadSize', 1);
end

title('带边界约束和障碍物避让的随机目标运动轨迹');
xlabel('X位置 (m)');
ylabel('Y位置 (m)');
grid on;
axis equal;
axis([x_min_bound-50, x_max_bound+50, y_min_bound-50, y_max_bound+50]);
legend('边界', '轨迹', '起点', '终点', '位置标记', 'Location', 'best');

% 2. 位置随时间变化
subplot(2, 2, 3);
plot(t, target_pos(1, :), 'b-', 'LineWidth', 1.5, 'DisplayName', 'X位置');
hold on;
plot(t, target_pos(2, :), 'r-', 'LineWidth', 1.5, 'DisplayName', 'Y位置');
% 添加边界线
plot([t(1), t(end)], [x_min_bound, x_min_bound], 'k--', 'LineWidth', 1, 'DisplayName', 'X下限');
plot([t(1), t(end)], [x_max_bound, x_max_bound], 'k--', 'LineWidth', 1, 'DisplayName', 'X上限');
plot([t(1), t(end)], [y_min_bound, y_min_bound], 'm--', 'LineWidth', 1, 'DisplayName', 'Y下限');
plot([t(1), t(end)], [y_max_bound, y_max_bound], 'm--', 'LineWidth', 1, 'DisplayName', 'Y上限');
title('位置随时间变化');
xlabel('时间 (s)');
ylabel('位置 (m)');
grid on;
legend('Location', 'best');

% 3. 速度随时间变化
subplot(2, 2, 4);
speed = sqrt(target_vel(1, :).^2 + target_vel(2, :).^2);
plot(t, speed, 'm-', 'LineWidth', 1.5, 'DisplayName', '速度大小');
hold on;
plot(t, target_vel(1, :), 'b-', 'LineWidth', 1.5, 'DisplayName', 'X方向速度');
plot(t, target_vel(2, :), 'r-', 'LineWidth', 1.5, 'DisplayName', 'Y方向速度');
title('速度随时间变化');
xlabel('时间 (s)');
ylabel('速度 (m/s)');
grid on;
legend('Location', 'best');

% 添加运动参数说明
annotation('textbox', [0.05, 0.01, 0.9, 0.05], 'String', ...
    sprintf('运动参数: 最小速度=%.1f m/s, 最大速度=%.1f m/s, 最大加速度=%.1f m/s², 方向改变概率=%.2f | 碰撞次数: %d', ...
    min_speed, max_speed, max_acceleration, direction_change_prob, collision_count), ...
    'EdgeColor', 'none', 'HorizontalAlignment', 'center', 'FontSize', 10);

%% 动画演示（带边界和障碍物）
animate = true; % 设置为true以显示动画

if animate
    figure;
    set(gcf, 'Position', [100, 100, 800, 800]);
    hold on;
    
    % 绘制边界
    rectangle('Position', [x_min_bound, y_min_bound, x_max_bound-x_min_bound, y_max_bound-y_min_bound], ...
              'EdgeColor', 'k', 'LineWidth', 1.5, 'LineStyle', '--');
    
    % 绘制障碍物
    for i = 1:size(obstacles, 1)
        viscircles(obstacles(i, 1:2), obstacles(i, 3), 'Color', 'r', 'LineWidth', 1.5);
        text(obstacles(i, 1), obstacles(i, 2), sprintf('障碍物%d', i), ...
            'HorizontalAlignment', 'center', 'FontSize', 10, 'Color', 'r');
    end
    
    % 绘制完整轨迹
    plot(target_pos(1, :), target_pos(2, :), 'b-', 'LineWidth', 1);
    scatter(target_pos(1, 1), target_pos(2, 1), 100, 'g', 'filled', 'MarkerEdgeColor', 'k');
    scatter(target_pos(1, end), target_pos(2, end), 100, 'r', 'filled', 'MarkerEdgeColor', 'k');
    
    title('带边界约束和障碍物避让的随机目标运动轨迹动画');
    xlabel('X位置 (m)');
    ylabel('Y位置 (m)');
    grid on;
    axis equal;
    axis([x_min_bound-50, x_max_bound+50, y_min_bound-50, y_max_bound+50]);
    
    % 创建目标标记
    target_marker = scatter(target_pos(1, 1), target_pos(2, 1), 150, 'r', 'filled', 'MarkerEdgeColor', 'k');
    velocity_vector = quiver(target_pos(1, 1), target_pos(2, 1), ...
                           target_vel(1, 1), target_vel(2, 1), ...
                           0.5, 'r', 'LineWidth', 2, 'MaxHeadSize', 1);
    
    % 动画循环
    for k = 1:5:n_steps % 每5步更新一次以加快动画速度
        % 更新目标位置
        set(target_marker, 'XData', target_pos(1, k), 'YData', target_pos(2, k));
        
        % 更新速度向量
        set(velocity_vector, 'XData', target_pos(1, k), 'YData', target_pos(2, k), ...
            'UData', target_vel(1, k), 'VData', target_vel(2, k));
        
        % 添加时间标签
        title(sprintf('带边界约束和障碍物避让的随机目标运动轨迹动画 (时间: %.1f s)', t(k)));
        
        % 暂停以显示动画
        pause(0.05);
    end
end