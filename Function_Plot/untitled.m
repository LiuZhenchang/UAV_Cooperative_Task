
%% 1. 初始化参数
numUAVs = 4;
% 从数据中获取时间步数
N = size(UAV_Coordinate(1).state_history, 1);  
% 假设目标和无人机有相同的时间步数

% 设置无人机颜色和标记
uav_colors = lines(numUAVs);
uav_markers = {'o','s','^','d'};

% 设置目标点颜色和标记
numTargets = length(TAR);
target_color = [1 0 0]; % 红色
target_markers = {'p','h','*','+','x'}; % 五角星、六角星等

%% 2. 创建图形和静态对象
figure;
hold on;
grid on;
axis equal; % 使用相等的坐标轴比例，使圆柱体看起来是圆的
zlim([0, 200]); % 设定z轴范围
xlabel('X (m)');
ylabel('Y (m)');
zlabel('Z (m)');
title('无人机、目标与障碍物动态轨迹');
view(3); % 设置为三维视角

% --- 新增：绘制障碍物 ---
% 障碍物是静态的，在循环外一次性绘制完成
if exist('OBS', 'var') && ~isempty(OBS)
    numObs = length(OBS);
    obs_color = [0.6 0.6 0.6]; % 灰色
    obs_alpha = 0.5;           % 半透明

    for j = 1:numObs
        % 获取障碍物信息
        obs = OBS(j);
        radius = obs.r;
        x_center = obs.x;
        y_center = obs.y;
        
        % 生成一个单位圆柱的坐标
        [X, Y, Z] = cylinder(radius, 50); % 50个点使圆柱更平滑
        
        % 调整圆柱的高度和位置
        Z = Z * 100; % 设置高度为100m
        X_shifted = X + x_center;
        Y_shifted = Y + y_center;
        
        % 绘制表面
        surf(X_shifted, Y_shifted, Z, 'FaceColor', obs_color, 'EdgeColor', 'red', 'FaceAlpha', obs_alpha);
    end
end


%% 3. 初始化动态绘图对象
% 初始化无人机绘图对象
traj_lines = gobjects(numUAVs,1);
point_markers = gobjects(numUAVs,1);
for i = 1:numUAVs
    traj_lines(i) = plot3(NaN,NaN,NaN, 'Color', uav_colors(i,:), 'LineWidth', 1.5);
    point_markers(i) = plot3(NaN,NaN,NaN, uav_markers{i}, 'MarkerSize', 8, ...
                             'MarkerFaceColor', uav_colors(i,:), 'MarkerEdgeColor', 'k');
end

% --- 新增：初始化目标点绘图对象 ---
target_traj_lines = gobjects(numTargets, 1);
target_point_markers = gobjects(numTargets, 1);
for k = 1:numTargets
    % 目标轨迹用虚线表示
    target_traj_lines(k) = plot(NaN,NaN ,'--', 'Color', target_color, 'LineWidth', 1);
    % 目标当前点用指定标记
    target_point_markers(k) = plot(NaN,NaN, target_markers{k}, 'MarkerSize', 10, ...
                                    'Color', target_color, 'LineWidth', 2);
end

ellipse_handles = gobjects(numUAVs,1);

% --- 新增：创建图例 ---
legend_handles = [point_markers; target_point_markers];
legend_labels = [arrayfun(@(x) sprintf('UAV %d', x), 1:numUAVs, 'UniformOutput', false), ...
                 arrayfun(@(x) sprintf('Target %d', x), 1:numTargets, 'UniformOutput', false)];
legend(legend_handles, legend_labels, 'Location', 'northeastoutside');


%% 4. 动画循环
for t = 1:N
    % 更新无人机轨迹
    for i = 1:numUAVs
        trajectory = UAV_Coordinate(i).state_history(1:t, 1:3);
        set(traj_lines(i), 'XData', trajectory(:,1), 'YData', trajectory(:,2), 'ZData', trajectory(:,3));
        set(point_markers(i), 'XData', trajectory(end,1), 'YData', trajectory(end,2), 'ZData', trajectory(end,3));
        
        if isgraphics(ellipse_handles(i))
            delete(ellipse_handles(i));
        end
        % 您原来的椭圆绘制函数调用（如果需要可以取消注释）
        ellipse_handles(i) = EllipsePlot(UAV_Coordinate, i, t, uav_colors);
    end
    
    % --- 新增：更新目标点轨迹 ---
    for k = 1:numTargets
        % 确保目标的历史位置数据足够长
        if size(TAR(k).history_position, 1) >= t
            target_traj = TAR(k).history_position(1:t, :);
            set(target_traj_lines(k), 'XData', target_traj(:,1), ...
                                      'YData', target_traj(:,2));
            set(target_point_markers(k), 'XData', target_traj(end,1), ...
                                         'YData', target_traj(end,2));
        end
    end
    
    drawnow;
    pause(0.1);  % 控制动画速度
end
hold off;